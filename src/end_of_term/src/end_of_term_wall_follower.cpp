#include <algorithm>
#include <cmath>
#include <memory>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

class EndOfTermWallFollower : public rclcpp::Node
{
public:
  EndOfTermWallFollower()
  : Node("end_of_term_wall_follower")
  {
    this->declare_parameter<double>("safety_distance", 0.50);
    this->declare_parameter<double>("forward_speed", 0.34);
    this->declare_parameter<double>("turn_speed", 0.85);

    safety_distance_ = this->get_parameter("safety_distance").as_double();
    forward_speed_ = this->get_parameter("forward_speed").as_double();
    turn_speed_ = this->get_parameter("turn_speed").as_double();

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      std::bind(&EndOfTermWallFollower::scanCallback, this, std::placeholders::_1));
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

    RCLCPP_INFO(this->get_logger(), "end_of_term_wall_follower started (safety=%.2fm)",
      safety_distance_);
  }

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    const size_t n = msg->ranges.size();
    if (n == 0) {
      return;
    }

    auto sectorMin = [&](size_t start, size_t end) {
      double m = 100.0;
      for (size_t i = start; i < end && i < n; ++i) {
        const float d = msg->ranges[i];
        if (std::isfinite(d) && d > 0.08f && d < m) {
          m = static_cast<double>(d);
        }
      }
      return m;
    };

    const size_t cone = std::max<size_t>(1, n / 12);
    const size_t side = std::max<size_t>(1, n / 4);
    const double front_dist = std::min(sectorMin(0, cone), sectorMin(n - cone, n));
    const double left_dist = sectorMin(cone, side);
    const double right_dist = sectorMin(n - side, n - cone);

    geometry_msgs::msg::Twist twist;
    if (front_dist < safety_distance_) {
      twist.linear.x = -0.08;
      twist.angular.z = (left_dist >= right_dist) ? turn_speed_ : -turn_speed_;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "Obstacle at %.2fm! Avoiding...", front_dist);
    } else {
      twist.linear.x = forward_speed_;
      twist.angular.z = 0.0;
    }
    cmd_pub_->publish(twist);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  double safety_distance_{0.50};
  double forward_speed_{0.20};
  double turn_speed_{0.55};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EndOfTermWallFollower>());
  rclcpp::shutdown();
  return 0;
}
