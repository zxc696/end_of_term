#include <chrono>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class EndOfTermTfMonitor : public rclcpp::Node
{
public:
  EndOfTermTfMonitor()
  : Node("end_of_term_tf_monitor")
  {
    this->declare_parameter<std::string>("target_frame", "map");
    this->declare_parameter<std::string>("source_frame", "base_footprint");

    target_frame_ = this->get_parameter("target_frame").as_string();
    source_frame_ = this->get_parameter("source_frame").as_string();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&EndOfTermTfMonitor::timerCallback, this));
  }

private:
  void timerCallback()
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(
        target_frame_, source_frame_, tf2::TimePointZero);
      RCLCPP_INFO(this->get_logger(),
        "[%s -> %s] x=%.3f, y=%.3f, z=%.3f",
        target_frame_.c_str(), source_frame_.c_str(),
        tf.transform.translation.x,
        tf.transform.translation.y,
        tf.transform.translation.z);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "TF lookup failed: %s", ex.what());
    }
  }

  std::string target_frame_;
  std::string source_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EndOfTermTfMonitor>());
  rclcpp::shutdown();
  return 0;
}
