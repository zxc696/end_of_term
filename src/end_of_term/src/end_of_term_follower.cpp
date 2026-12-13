#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class EndOfTermFollowerNode : public rclcpp::Node
{
public:
  EndOfTermFollowerNode()
  : Node("end_of_term_follower")
  {
    this->declare_parameter<std::string>("my_frame", "robot_2/base_footprint");
    this->declare_parameter<std::string>("leader_frame", "base_footprint");
    this->declare_parameter<std::string>("scan_topic", "scan");
    this->declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
    this->declare_parameter<double>("follow_distance", 0.75);
    this->declare_parameter<double>("safety_distance", 0.42);
    this->declare_parameter<double>("max_linear_vel", 0.44);
    this->declare_parameter<double>("max_angular_vel", 1.80);
    this->declare_parameter<double>("kp_linear", 0.85);
    this->declare_parameter<double>("kp_angular", 1.90);
    this->declare_parameter<bool>("enabled", true);

    my_frame_ = this->get_parameter("my_frame").as_string();
    leader_frame_ = this->get_parameter("leader_frame").as_string();
    const std::string scan_topic = this->get_parameter("scan_topic").as_string();
    const std::string cmd_vel_topic = this->get_parameter("cmd_vel_topic").as_string();
    follow_distance_ = this->get_parameter("follow_distance").as_double();
    safety_distance_ = this->get_parameter("safety_distance").as_double();
    max_linear_vel_ = this->get_parameter("max_linear_vel").as_double();
    max_angular_vel_ = this->get_parameter("max_angular_vel").as_double();
    kp_linear_ = this->get_parameter("kp_linear").as_double();
    kp_angular_ = this->get_parameter("kp_angular").as_double();
    enabled_ = this->get_parameter("enabled").as_bool();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      std::bind(&EndOfTermFollowerNode::scanCallback, this, std::placeholders::_1));

    enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "follow_enable", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        enabled_ = msg->data;
        RCLCPP_INFO(this->get_logger(), "Leader-Follower tracking %s",
          enabled_ ? "ENABLED" : "DISABLED");
        if (!enabled_) {
          geometry_msgs::msg::Twist stop;
          vel_pub_->publish(stop);
        }
      });

    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&EndOfTermFollowerNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(),
      "end_of_term_follower ready: [%s] -> Leader [%s] | follow_dist=%.2fm | safety=%.2fm",
      my_frame_.c_str(), leader_frame_.c_str(), follow_distance_, safety_distance_);
  }

private:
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

    const size_t front_cone = std::max<size_t>(1, n / 12);  // ~30 deg each side
    const size_t side_cone = std::max<size_t>(1, n / 4);    // ~90 deg side

    const double fl = sectorMin(0, front_cone);
    const double fr = sectorMin(n - front_cone, n);
    const double left_dist = sectorMin(front_cone, side_cone);
    const double right_dist = sectorMin(n - side_cone, n - front_cone);

    std::lock_guard<std::mutex> lock(scan_mutex_);
    front_min_ = std::min(fl, fr);
    front_left_min_ = fl;
    front_right_min_ = fr;
    side_left_min_ = left_dist;
    side_right_min_ = right_dist;
  }

  void controlLoop()
  {
    geometry_msgs::msg::Twist cmd;
    if (!enabled_) {
      vel_pub_->publish(cmd);
      return;
    }

    if (!tf_buffer_->canTransform(my_frame_, leader_frame_, tf2::TimePointZero)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
        "Waiting for TF transform %s -> %s", my_frame_.c_str(), leader_frame_.c_str());
      vel_pub_->publish(cmd);
      return;
    }

    double dx = 0.0;
    double dy = 0.0;
    try {
      const auto tf = tf_buffer_->lookupTransform(my_frame_, leader_frame_, tf2::TimePointZero);
      dx = tf.transform.translation.x;
      dy = tf.transform.translation.y;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "TF lookup failed: %s", ex.what());
      vel_pub_->publish(cmd);
      return;
    }

    const double leader_dist = std::hypot(dx, dy);
    const double leader_angle = std::atan2(dy, dx);

    double front_min = 100.0;
    double side_left = 100.0;
    double side_right = 100.0;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      front_min = front_min_;
      side_left = side_left_min_;
      side_right = side_right_min_;
    }

    // Priority 1: Already within safe following spacing of the leader -> smoothly align & hold
    if (leader_dist <= follow_distance_) {
      cmd.linear.x = 0.0;
      if (std::abs(leader_angle) > 0.25) {
        cmd.angular.z = std::clamp(0.8 * leader_angle, -0.6, 0.6);
      } else {
        cmd.angular.z = 0.0;
      }
      vel_pub_->publish(cmd);
      return;
    }

    // Check if the close lidar reading is actually the leader itself ahead of us
    const bool reading_is_leader =
      (std::abs(leader_angle) < 0.55) &&
      (std::abs(front_min - (leader_dist - 0.22)) < 0.22);

    // Priority 2: Local LiDAR obstacle avoidance (non-leader obstacle in front)
    if (front_min < safety_distance_ && !reading_is_leader) {
      cmd.linear.x = (front_min < 0.28) ? -0.05 : 0.03;
      const double turn_dir = (side_left >= side_right) ? 1.0 : -1.0;
      cmd.angular.z = turn_dir * 0.75;
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1500,
        "[FOLLOWER] Avoiding obstacle (dist=%.2fm), turning %s",
        front_min, turn_dir > 0 ? "LEFT" : "RIGHT");
      vel_pub_->publish(cmd);
      return;
    }

    // Priority 3: Proportional Leader-Follower tracking
    double lin_vel = kp_linear_ * (leader_dist - follow_distance_);
    // Slow down linear velocity when turning sharply toward leader
    if (std::abs(leader_angle) > 0.7) {
      lin_vel *= 0.25;
    } else if (std::abs(leader_angle) > 0.35) {
      lin_vel *= 0.60;
    }
    cmd.linear.x = std::clamp(lin_vel, 0.0, max_linear_vel_);
    cmd.angular.z = std::clamp(kp_angular_ * leader_angle, -max_angular_vel_, max_angular_vel_);

    vel_pub_->publish(cmd);
  }

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string my_frame_;
  std::string leader_frame_;
  double follow_distance_{0.75};
  double safety_distance_{0.42};
  double max_linear_vel_{0.22};
  double max_angular_vel_{1.20};
  double kp_linear_{0.55};
  double kp_angular_{1.60};
  bool enabled_{true};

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
  rclcpp::spin(std::make_shared<EndOfTermFollowerNode>());
  rclcpp::shutdown();
  return 0;
}
