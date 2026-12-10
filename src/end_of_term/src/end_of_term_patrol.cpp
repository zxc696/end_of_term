#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

double normalizeAngle(double a)
{
  while (a > M_PI) {
    a -= 2.0 * M_PI;
  }
  while (a < -M_PI) {
    a += 2.0 * M_PI;
  }
  return a;
}

}  // namespace

class EndOfTermPatrolNode : public rclcpp::Node
{
public:
  EndOfTermPatrolNode()
  : Node("end_of_term_patrol")
  {
    this->declare_parameter<std::string>("my_frame", "robot_3/base_footprint");
    this->declare_parameter<std::vector<std::string>>(
      "peer_frames", std::vector<std::string>{"base_footprint", "robot_2/base_footprint"});
    this->declare_parameter<double>("cruise_speed", 0.20);
    this->declare_parameter<double>("max_angular_vel", 1.00);
    this->declare_parameter<double>("meeting_detect_dist", 1.25);
    this->declare_parameter<double>("yield_dist", 0.52);
    this->declare_parameter<double>("obstacle_dist", 0.45);
    this->declare_parameter<bool>("enabled", true);

    my_frame_ = this->get_parameter("my_frame").as_string();
    peer_frames_ = this->get_parameter("peer_frames").as_string_array();
    cruise_speed_ = this->get_parameter("cruise_speed").as_double();
    max_angular_vel_ = this->get_parameter("max_angular_vel").as_double();
    meeting_detect_dist_ = this->get_parameter("meeting_detect_dist").as_double();
    yield_dist_ = this->get_parameter("yield_dist").as_double();
    obstacle_dist_ = this->get_parameter("obstacle_dist").as_double();
    enabled_ = this->get_parameter("enabled").as_bool();

    // Continuous autonomous patrol loop across Main Hallway, Living Room, and South Courtyard
    // Designed to regularly pass Robot 1 & Robot 2 for bidirectional meeting (雙向交會) demos.
    waypoints_ = {
      {2.90, 0.40},   // 0: East Hallway
      {0.20, 0.40},   // 1: Main Hallway center (bidirectional meeting zone)
      {-2.00, 0.50},  // 2: Living Room SE (bidirectional meeting zone)
      {-4.20, 1.20},  // 3: Living Room West
      {-4.20, 3.60},  // 4: Living Room NW (near Bedroom entrance)
      {-2.20, 4.10},  // 5: Living Room North
      {-1.60, 1.40},  // 6: Between table & pillar
      {1.25, 0.40},   // 7: Main Hallway doorway north
      {1.25, -0.95},  // 8: Enter South Courtyard (clears Mailbox)
      {-0.80, -1.05}, // 9: Courtyard North-center
      {-3.60, -1.05}, // 10: Courtyard NW
      {-3.60, -3.70}, // 11: Courtyard SW
      {-1.20, -2.60}, // 12: Courtyard center
      {0.65, -2.60},  // 13: Courtyard center-east
      {0.85, -4.10},  // 14: South of table barrier
      {3.30, -4.10},  // 15: Courtyard SE
      {3.40, -1.10},  // 16: Courtyard NE
      {1.28, -0.95},  // 17: Courtyard doorway south
      {1.28, 0.40},   // 18: Return to Main Hallway -> loop to 0
    };

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "odom", 10,
      std::bind(&EndOfTermPatrolNode::odomCallback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      std::bind(&EndOfTermPatrolNode::scanCallback, this, std::placeholders::_1));

    enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "patrol_enable", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        enabled_ = msg->data;
        RCLCPP_INFO(this->get_logger(), "Autonomous Patrol Robot (robot_3) %s",
          enabled_ ? "ENABLED" : "PAUSED");
        if (!enabled_) {
          vel_pub_->publish(geometry_msgs::msg::Twist());
          state_ = "PAUSED";
          status_msg_ = "Patrol paused by user";
          publishStatus();
        }
      });

    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    status_pub_ = this->create_publisher<std_msgs::msg::String>("status", 10);

    control_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&EndOfTermPatrolNode::controlLoop, this));

    status_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&EndOfTermPatrolNode::publishStatus, this));

    RCLCPP_INFO(this->get_logger(),
      "end_of_term_patrol started (%zu loop waypoints, meeting_dist=%.2fm)",
      waypoints_.size(), meeting_detect_dist_);
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const auto & p = msg->pose.pose.position;
    const auto & q = msg->pose.pose.orientation;
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    x_ = p.x;
    y_ = p.y;
    yaw_ = yaw;
    has_odom_ = true;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    const size_t n = scan->ranges.size();
    if (n == 0) {
      return;
    }

    auto sectorMin = [&](size_t start, size_t end) {
      double m = 100.0;
      for (size_t i = start; i < end && i < n; ++i) {
        const float d = scan->ranges[i];
        if (std::isfinite(d) && d > 0.08f && d < m) {
          m = static_cast<double>(d);
        }
      }
      return m;
    };

    const size_t front_cone = std::max<size_t>(1, n / 12);  // +/- 30 deg
    const size_t side_end = std::max<size_t>(1, n / 3);     // 30..120 deg

    const double fl = sectorMin(0, front_cone);
    const double fr = sectorMin(n - front_cone, n);
    const double left_min = sectorMin(front_cone, side_end);
    const double right_min = sectorMin(n - side_end, n - front_cone);

    std::lock_guard<std::mutex> lock(scan_mutex_);
    front_min_ = std::min(fl, fr);
    front_left_min_ = fl;
    front_right_min_ = fr;
    side_left_min_ = left_min;
    side_right_min_ = right_min;
  }

  struct PeerInfo
  {
    bool ahead{false};
    double dist{100.0};
    double angle{0.0};
    std::string frame;
  };

  PeerInfo detectNearestPeerAhead()
  {
    PeerInfo best;
    for (const auto & peer : peer_frames_) {
      if (!tf_buffer_->canTransform(my_frame_, peer, tf2::TimePointZero)) {
        continue;
      }
      try {
        const auto tf = tf_buffer_->lookupTransform(my_frame_, peer, tf2::TimePointZero);
        const double px = tf.transform.translation.x;
        const double py = tf.transform.translation.y;
        const double d = std::hypot(px, py);
        const double ang = std::atan2(py, px);
        if (d < best.dist) {
          best.dist = d;
          best.angle = ang;
          best.frame = peer;
          best.ahead = (d < meeting_detect_dist_) && (std::abs(ang) < 1.15);
        }
      } catch (const tf2::TransformException &) {
      }
    }
    return best;
  }

  void controlLoop()
  {
    geometry_msgs::msg::Twist cmd;
    if (!enabled_) {
      vel_pub_->publish(cmd);
      return;
    }
    if (!has_odom_) {
      return;
    }

    double front_min = 100.0;
    double side_left = 100.0;
    double side_right = 100.0;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      front_min = front_min_;
      side_left = side_left_min_;
      side_right = side_right_min_;
    }

    const PeerInfo peer = detectNearestPeerAhead();
    nearest_peer_dist_ = (peer.dist < 99.0) ? peer.dist : -1.0;

    // Advance waypoint when reached
    auto [tx, ty] = waypoints_[wp_idx_];
    double dist_to_wp = std::hypot(tx - x_, ty - y_);
    if (dist_to_wp < 0.28) {
      wp_idx_ = (wp_idx_ + 1) % waypoints_.size();
      blocked_ticks_ = 0;
      tx = waypoints_[wp_idx_].first;
      ty = waypoints_[wp_idx_].second;
      dist_to_wp = std::hypot(tx - x_, ty - y_);
      RCLCPP_INFO(this->get_logger(),
        "[PATROL] Reached WP -> heading to WP %zu/%zu (%.2f, %.2f)",
        wp_idx_ + 1, waypoints_.size(), tx, ty);
    }

    // Priority 1: Bidirectional Meeting (雙向交會 — Right-hand passing + Yielding)
    if (peer.ahead) {
      state_ = "PASSING_MEETING";
      if (peer.dist < yield_dist_ || front_min < 0.36) {
        // Too close -> gently back up and angle toward the clearer side (prefer right-hand pass)
        cmd.linear.x = -0.05;
        const double pass_dir = (side_right >= 0.45) ? -1.0 : ((side_left >= 0.45) ? 1.0 : -1.0);
        cmd.angular.z = pass_dir * 0.78;
        status_msg_ = "雙向交會禮讓避障 (Yielding to " + peer.frame + ")";
      } else {
        // Right-hand passing rule: slow down and veer right (unless right wall is too close)
        cmd.linear.x = 0.11;
        const double pass_dir = (side_right >= 0.48) ? -1.0 : 1.0;
        cmd.angular.z = pass_dir * 0.62;
        status_msg_ = "雙向交會靠右繞行 (Passing " + peer.frame + ")";
      }
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1500,
        "[PATROL] Bidirectional meeting with %s (dist=%.2fm) -> steering %s",
        peer.frame.c_str(), peer.dist, cmd.angular.z < 0 ? "RIGHT" : "LEFT");
      vel_pub_->publish(cmd);
      return;
    }

    // Priority 2: Generic LiDAR obstacle avoidance
    if (front_min < obstacle_dist_) {
      state_ = "AVOIDING";
      ++blocked_ticks_;
      cmd.linear.x = (front_min < 0.30) ? -0.06 : 0.03;
      const double turn_dir = (side_right >= side_left) ? -1.0 : 1.0;
      cmd.angular.z = turn_dir * 0.75;
      status_msg_ = "閃避障礙物中 (Avoiding obstacle)";

      // Prevent long stalls if another robot parks directly on a waypoint
      if (blocked_ticks_ > 100 && dist_to_wp < 1.3) {
        wp_idx_ = (wp_idx_ + 1) % waypoints_.size();
        blocked_ticks_ = 0;
        RCLCPP_WARN(this->get_logger(),
          "[PATROL] Waypoint temporarily blocked -> advancing to WP %zu", wp_idx_ + 1);
      }
      vel_pub_->publish(cmd);
      return;
    }

    blocked_ticks_ = 0;

    // Priority 3: Smooth autonomous loop patrolling
    state_ = "PATROLLING";
    const double desired_yaw = std::atan2(ty - y_, tx - x_);
    const double yaw_err = normalizeAngle(desired_yaw - yaw_);

    if (std::abs(yaw_err) > 0.45) {
      cmd.linear.x = 0.02;
      cmd.angular.z = std::clamp(1.4 * yaw_err, -max_angular_vel_, max_angular_vel_);
    } else {
      const double speed = std::clamp(0.45 * dist_to_wp, 0.09, cruise_speed_);
      cmd.linear.x = speed;
      cmd.angular.z = std::clamp(1.4 * yaw_err, -max_angular_vel_, max_angular_vel_);
    }

    std::ostringstream oss;
    oss << "自主巡航中 WP " << (wp_idx_ + 1) << "/" << waypoints_.size();
    status_msg_ = oss.str();

    vel_pub_->publish(cmd);
  }

  void publishStatus()
  {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    oss << "{"
        << "\"enabled\":" << (enabled_ ? "true" : "false") << ","
        << "\"state\":\"" << state_ << "\","
        << "\"wp\":" << (wp_idx_ + 1) << ","
        << "\"wp_total\":" << waypoints_.size() << ","
        << "\"nearest_peer_dist\":" << nearest_peer_dist_ << ","
        << "\"message\":\"" << status_msg_ << "\""
        << "}";
    std_msgs::msg::String msg;
    msg.data = oss.str();
    status_pub_->publish(msg);
  }

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::string my_frame_;
  std::vector<std::string> peer_frames_;
  std::vector<std::pair<double, double>> waypoints_;
  size_t wp_idx_{0};
  int blocked_ticks_{0};

  double cruise_speed_{0.20};
  double max_angular_vel_{1.00};
  double meeting_detect_dist_{1.25};
  double yield_dist_{0.52};
  double obstacle_dist_{0.45};
  bool enabled_{true};

  bool has_odom_{false};
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  double nearest_peer_dist_{-1.0};
  std::string state_{"PATROLLING"};
  std::string status_msg_{"Initializing patrol..."};

  std::mutex scan_mutex_;
  double front_min_{100.0};
  double front_left_min_{100.0};
  double front_right_min_{100.0};
  double side_left_min_{100.0};
  double side_right_min_{100.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EndOfTermPatrolNode>());
  rclcpp::shutdown();
  return 0;
}
