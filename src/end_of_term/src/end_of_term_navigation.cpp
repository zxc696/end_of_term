#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <deque>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

namespace
{

enum class ControlMode
{
  TELEOP,
  AUTO,
  WALL_FOLLOW
};

enum class AvoidPhase
{
  FORWARD,
  BACKWARD,
  ROTATE
};

struct RoomInfo
{
  int id;
  std::string name;
  double x;
  double y;
  double yaw;
};

std::string modeToString(ControlMode mode)
{
  switch (mode) {
    case ControlMode::TELEOP:
      return "TELEOP";
    case ControlMode::AUTO:
      return "AUTO";
    case ControlMode::WALL_FOLLOW:
      return "WALL_FOLLOW";
  }
  return "UNKNOWN";
}

std::string escapeJson(const std::string & input)
{
  std::ostringstream oss;
  for (char c : input) {
    switch (c) {
      case '"': oss << "\\\""; break;
      case '\\': oss << "\\\\"; break;
      case '\n': oss << "\\n"; break;
      case '\r': oss << "\\r"; break;
      default: oss << c; break;
    }
  }
  return oss.str();
}

}  // namespace

class EndOfTermNavigationNode : public rclcpp::Node
{
public:
  EndOfTermNavigationNode()
  : Node("end_of_term_navigation")
  {
    this->declare_parameter<double>("safety_distance", 0.50);
    this->declare_parameter<double>("forward_speed", 0.32);
    this->declare_parameter<double>("turn_speed", 0.85);
    this->declare_parameter<double>("back_speed", -0.16);
    this->declare_parameter<bool>("enable_keyboard", true);
    this->declare_parameter<std::string>("default_mode", "TELEOP");
    this->declare_parameter<std::string>("default_controller", "DWB");
    this->declare_parameter<std::string>("default_planner", "AStar");

    safety_distance_ = this->get_parameter("safety_distance").as_double();
    forward_speed_ = this->get_parameter("forward_speed").as_double();
    turn_speed_ = this->get_parameter("turn_speed").as_double();
    back_speed_ = this->get_parameter("back_speed").as_double();
    enable_keyboard_ = this->get_parameter("enable_keyboard").as_bool();

    const std::string init_mode = this->get_parameter("default_mode").as_string();
    if (init_mode == "AUTO" || init_mode == "auto") {
      current_mode_ = ControlMode::AUTO;
      status_message_ = "Ready in AUTO mode. Select Room 1-9 or switch mode.";
    } else if (init_mode == "WALL_FOLLOW" || init_mode == "wall_follow") {
      current_mode_ = ControlMode::WALL_FOLLOW;
      nav_state_ = "AVOIDING";
      status_message_ = "Ready in WALL_FOLLOW mode.";
    } else {
      current_mode_ = ControlMode::TELEOP;
      status_message_ = "Ready in TELEOP (manual) mode. Use WASD/Arrows, or switch to AUTO / use AI Agent.";
    }

    const std::string init_ctrl = this->get_parameter("default_controller").as_string();
    if (init_ctrl == "rpp" || init_ctrl == "RPP" || init_ctrl == "PurePursuit" ||
      init_ctrl == "pure_pursuit")
    {
      active_controller_ = "PurePursuit";
    } else {
      active_controller_ = "DWB";
    }
    const std::string init_plan = this->get_parameter("default_planner").as_string();
    active_planner_ = (init_plan == "Dijkstra" || init_plan == "dijkstra") ? "Dijkstra" : "AStar";

    // Verified coordinates in the modified end_of_term_house map
    rooms_ = {
      {1, {1, "Storage (左下儲藏室)", -6.30, -2.20, 0.00}},
      {2, {2, "Bedroom (左上臥室)", -6.10, 3.00, 0.00}},
      {3, {3, "Living North (客廳北側)", -2.60, 4.00, 0.00}},
      {4, {4, "East Hall (右上大廳)", 6.30, 2.00, 3.14}},
      {5, {5, "Study (中央書房)", 1.10, 3.20, -1.57}},
      {6, {6, "Dining (右下餐廳)", 5.80, -1.30, -1.57}},
      {7, {7, "Courtyard East (東南庭院)", 2.80, -2.80, 3.14}},
      {8, {8, "Courtyard West (西南庭院)", -2.20, -3.60, 0.00}},
      {9, {9, "Living Hub (客廳起點)", -3.00, 1.00, 0.00}},
    };

    vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    status_pub_ = this->create_publisher<std_msgs::msg::String>("/end_of_term/status", 10);

    auto selector_qos = rclcpp::QoS(1).transient_local().reliable();
    controller_sel_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/controller_selector", selector_qos);
    planner_sel_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/planner_selector", selector_qos);

    // Web/CLI-friendly volatile relay topics (eliminates QoS mismatch warnings with rosbridge)
    controller_req_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/end_of_term/select_controller", 10,
      std::bind(&EndOfTermNavigationNode::controllerSelectorCallback, this, std::placeholders::_1));

    planner_req_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/end_of_term/select_planner", 10,
      std::bind(&EndOfTermNavigationNode::plannerSelectorCallback, this, std::placeholders::_1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&EndOfTermNavigationNode::scanCallback, this, std::placeholders::_1));

    room_sub_ = this->create_subscription<std_msgs::msg::Int32>(
      "/room_num", 10,
      std::bind(&EndOfTermNavigationNode::roomCallback, this, std::placeholders::_1));

    room_seq_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/end_of_term/room_sequence", 10,
      std::bind(&EndOfTermNavigationNode::roomSequenceCallback, this, std::placeholders::_1));

    custom_goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/end_of_term/custom_goal", 10,
      std::bind(&EndOfTermNavigationNode::customGoalCallback, this, std::placeholders::_1));

    mode_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/mode", 10,
      std::bind(&EndOfTermNavigationNode::modeCallback, this, std::placeholders::_1));

    action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    if (enable_keyboard_ && isatty(STDIN_FILENO)) {
      initTermios();
      tty_enabled_ = true;
    }

    control_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&EndOfTermNavigationNode::controlLoop, this));

    status_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&EndOfTermNavigationNode::publishStatus, this));

    RCLCPP_INFO(this->get_logger(), "====================================================");
    RCLCPP_INFO(this->get_logger(), "end_of_term_navigation started (TTY keyboard: %s)",
      tty_enabled_ ? "ON" : "OFF (controlled via topics/Web HMI)");
    RCLCPP_INFO(this->get_logger(), "  Modes: 't'=TELEOP | 'v'=WALL_FOLLOW | 'o'=AUTO");
    RCLCPP_INFO(this->get_logger(), "  TELEOP keys: w/s linear, a/d angular, x stop");
    RCLCPP_INFO(this->get_logger(), "  AUTO keys: 1-9 room goal, 0 patrol tour, c cancel");
    RCLCPP_INFO(this->get_logger(), "  Algorithm keys: 'p' toggle DWB/PurePursuit, 'g' toggle AStar/Dijkstra");
    RCLCPP_INFO(this->get_logger(), "  Topics: /mode, /room_num, /controller_selector, /planner_selector, /end_of_term/status");
    RCLCPP_INFO(this->get_logger(), "====================================================");
    publishAlgorithmSelection();
    publishStatus();
  }

  ~EndOfTermNavigationNode() override
  {
    stopRobot();
    if (tty_enabled_) {
      resetTermios();
    }
  }

private:
  void initTermios()
  {
    tcgetattr(STDIN_FILENO, &oldt_);
    newt_ = oldt_;
    newt_.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    tcsetattr(STDIN_FILENO, TCSANOW, &newt_);
  }

  void resetTermios()
  {
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt_);
  }

  int pollKeyboard()
  {
    if (!tty_enabled_) {
      return -1;
    }
    struct timeval tv;
    fd_set rdfs;
    tv.tv_sec = 0;
    tv.tv_usec = 0;
    FD_ZERO(&rdfs);
    FD_SET(STDIN_FILENO, &rdfs);
    if (select(STDIN_FILENO + 1, &rdfs, nullptr, nullptr, &tv) > 0 &&
      FD_ISSET(STDIN_FILENO, &rdfs))
    {
      unsigned char ch = 0;
      if (read(STDIN_FILENO, &ch, 1) == 1) {
        if (ch == 0x1b) {
          // Handle ANSI arrow key escape sequences: ESC [ A/B/C/D
          struct timeval tv2{0, 15000};
          fd_set r2;
          FD_ZERO(&r2);
          FD_SET(STDIN_FILENO, &r2);
          if (select(STDIN_FILENO + 1, &r2, nullptr, nullptr, &tv2) > 0) {
            unsigned char seq[2] = {0, 0};
            if (read(STDIN_FILENO, &seq[0], 1) == 1 && seq[0] == '[' &&
              read(STDIN_FILENO, &seq[1], 1) == 1)
            {
              switch (seq[1]) {
                case 'A': return 'w';  // Up arrow
                case 'B': return 's';  // Down arrow
                case 'D': return 'a';  // Left arrow
                case 'C': return 'd';  // Right arrow
                default: return -1;
              }
            }
          }
          return -1;
        }
        return static_cast<int>(ch);
      }
    }
    return -1;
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

    const size_t cone = std::max<size_t>(1, n / 12);   // ~30 deg each side
    const size_t side = std::max<size_t>(1, n / 4);    // ~90 deg side check
    const double front_left = sectorMin(0, cone);
    const double front_right = sectorMin(n - cone, n);
    const double left_clear = sectorMin(cone, side);
    const double right_clear = sectorMin(n - side, n - cone);

    std::lock_guard<std::mutex> lock(scan_mutex_);
    front_distance_ = std::min(front_left, front_right);
    prefer_left_turn_ = (left_clear >= right_clear);
  }

  void roomCallback(const std_msgs::msg::Int32::SharedPtr msg)
  {
    const int room_id = msg->data;
    if (room_id == -1) {
      RCLCPP_INFO(this->get_logger(), "[TOPIC] Cancel navigation requested via /room_num=-1");
      cancelNavigation("Navigation canceled by user");
      return;
    }
    if (room_id == 0 || (room_id >= 1 && room_id <= 9)) {
      RCLCPP_INFO(this->get_logger(), "[TOPIC] Received room_num: %d", room_id);
      if (current_mode_ != ControlMode::AUTO) {
        switchMode(ControlMode::AUTO, "Auto-switched to AUTO mode for room command");
      }
      startRoomRequest(room_id);
    } else {
      RCLCPP_WARN(this->get_logger(), "[TOPIC] Room number out of range: %d", room_id);
    }
  }

  void roomSequenceCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    std::vector<int> seq;
    std::string token;
    auto flushToken = [&]() {
      if (token.empty()) {
        return;
      }
      try {
        const int id = std::stoi(token);
        if (id >= 1 && id <= 9) {
          seq.push_back(id);
        }
      } catch (const std::exception &) {
      }
      token.clear();
    };
    for (char c : msg->data) {
      if (std::isdigit(static_cast<unsigned char>(c))) {
        token.push_back(c);
      } else {
        flushToken();
      }
    }
    flushToken();

    if (seq.empty()) {
      RCLCPP_WARN(this->get_logger(), "[TOPIC] Empty or invalid /end_of_term/room_sequence: '%s'",
        msg->data.c_str());
      return;
    }
    RCLCPP_INFO(this->get_logger(), "[TOPIC] Received custom room sequence (%zu rooms)", seq.size());
    if (current_mode_ != ControlMode::AUTO) {
      switchMode(ControlMode::AUTO, "Auto-switched to AUTO mode for custom room sequence");
    }
    startRoomSequence(seq);
  }

  void customGoalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    const double x = msg->pose.position.x;
    const double y = msg->pose.position.y;
    const auto & q = msg->pose.orientation;
    double yaw = 0.0;
    if (std::hypot(q.x, q.y) + std::hypot(q.z, q.w) > 1e-6) {
      yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }

    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) ||
      x < -7.1 || x > 7.1 || y < -4.9 || y > 5.1)
    {
      RCLCPP_WARN(this->get_logger(),
        "[TOPIC] Rejected out-of-bounds /end_of_term/custom_goal: (%.2f, %.2f, %.2f)", x, y, yaw);
      nav_state_ = "FAILED";
      status_message_ = "Custom goal out of map bounds";
      ++goal_sequence_id_;
      publishStatus();
      return;
    }

    RCLCPP_INFO(this->get_logger(),
      "[TOPIC] Received /end_of_term/custom_goal: (%.2f, %.2f, yaw=%.2f)", x, y, yaw);
    if (current_mode_ != ControlMode::AUTO) {
      switchMode(ControlMode::AUTO, "Auto-switched to AUTO mode for custom pose goal");
    }
    startCustomPoseGoal(x, y, yaw);
  }

  void controllerSelectorCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    const std::string & v = msg->data;
    std::string normalized;
    if (v == "PurePursuit" || v == "rpp" || v == "RPP" || v == "pure_pursuit") {
      normalized = "PurePursuit";
    } else if (v == "DWB" || v == "dwb") {
      normalized = "DWB";
    } else {
      RCLCPP_WARN(this->get_logger(), "Unknown controller_selector value: '%s'", v.c_str());
      return;
    }

    if (normalized != active_controller_) {
      active_controller_ = normalized;
      publishAlgorithmSelection();
      status_message_ = "Switched Local Controller to " + active_controller_;
      RCLCPP_INFO(this->get_logger(), "[ALGO] Local Controller -> %s", active_controller_.c_str());
      publishStatus();
    } else {
      publishAlgorithmSelection();
    }
  }

  void plannerSelectorCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    const std::string & v = msg->data;
    std::string normalized;
    if (v == "AStar" || v == "astar" || v == "A*") {
      normalized = "AStar";
    } else if (v == "Dijkstra" || v == "dijkstra") {
      normalized = "Dijkstra";
    } else {
      RCLCPP_WARN(this->get_logger(), "Unknown planner_selector value: '%s'", v.c_str());
      return;
    }

    if (normalized != active_planner_) {
      active_planner_ = normalized;
      publishAlgorithmSelection();
      status_message_ = "Switched Global Planner to " + active_planner_;
      RCLCPP_INFO(this->get_logger(), "[ALGO] Global Planner -> %s", active_planner_.c_str());
      publishStatus();
    } else {
      publishAlgorithmSelection();
    }
  }

  void publishAlgorithmSelection()
  {
    std_msgs::msg::String ctrl_msg;
    ctrl_msg.data = active_controller_;
    controller_sel_pub_->publish(ctrl_msg);

    std_msgs::msg::String plan_msg;
    plan_msg.data = active_planner_;
    planner_sel_pub_->publish(plan_msg);
  }

  void modeCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    if (msg->data.empty()) {
      return;
    }
    const char cmd = msg->data[0];
    RCLCPP_INFO(this->get_logger(), "[TOPIC] Received mode command: '%c'", cmd);
    handleModeCommand(cmd);
  }

  void handleModeCommand(char cmd)
  {
    switch (cmd) {
      case 't':
      case 'T':
        switchMode(ControlMode::TELEOP, "Switched to TELEOP mode");
        break;
      case 'v':
      case 'V':
        switchMode(ControlMode::WALL_FOLLOW, "Switched to WALL_FOLLOW obstacle avoidance mode");
        break;
      case 'o':
      case 'O':
        switchMode(ControlMode::AUTO, "Switched to AUTO Nav2 room navigation mode");
        break;
      case 'x':
      case 'X':
        switchMode(ControlMode::TELEOP, "Emergency stop -> TELEOP");
        break;
      case 'c':
      case 'C':
        cancelNavigation("Navigation goal canceled");
        break;
      case 'q':
      case 'Q':
        RCLCPP_INFO(this->get_logger(), "Quit command received. Shutting down node...");
        stopRobot();
        rclcpp::shutdown();
        break;
      default:
        RCLCPP_WARN(this->get_logger(), "Unknown mode command: '%c'", cmd);
        break;
    }
  }

  void switchMode(ControlMode new_mode, const std::string & reason)
  {
    const ControlMode prev_mode = current_mode_;
    if (prev_mode == ControlMode::AUTO && new_mode != ControlMode::AUTO) {
      cancelNavigation(reason);
    }
    current_mode_ = new_mode;
    kb_linear_vel_ = 0.0;
    kb_angular_vel_ = 0.0;
    kb_teleop_active_ = false;
    avoid_phase_ = AvoidPhase::FORWARD;

    if (new_mode != ControlMode::AUTO || prev_mode == ControlMode::TELEOP) {
      stopRobot();
    }

    if (new_mode == ControlMode::WALL_FOLLOW) {
      nav_state_ = "AVOIDING";
    } else if (new_mode == ControlMode::TELEOP) {
      nav_state_ = "IDLE";
    } else if (!nav_active_) {
      nav_state_ = "IDLE";
    }

    status_message_ = reason;
    RCLCPP_INFO(this->get_logger(), "[MODE] %s - %s", modeToString(current_mode_).c_str(), reason.c_str());
    publishStatus();
  }

  void stopRobot()
  {
    geometry_msgs::msg::Twist stop;
    vel_pub_->publish(stop);
  }

  void cancelNavigation(const std::string & reason)
  {
    room_queue_.clear();
    if (active_goal_handle_) {
      action_client_->async_cancel_goal(active_goal_handle_);
      active_goal_handle_.reset();
    }
    nav_active_ = false;
    active_room_id_ = -1;
    active_room_name_.clear();
    distance_remaining_ = 0.0;
    nav_state_ = "CANCELED";
    status_message_ = reason;
    publishStatus();
  }

  void startRoomRequest(int room_id)
  {
    if (room_id == 0) {
      // Multi-room patrol sequence across the house
      RCLCPP_INFO(this->get_logger(), "Starting Patrol Tour (Rooms 2->3->5->4->6->7->8->9)");
      startRoomSequence({2, 3, 5, 4, 6, 7, 8, 9});
    } else {
      startRoomSequence({room_id});
    }
  }

  void startRoomSequence(const std::vector<int> & ids)
  {
    room_queue_.clear();
    if (active_goal_handle_) {
      // Cancel previous goal cleanly before dispatching the new sequence
      action_client_->async_cancel_goal(active_goal_handle_);
      active_goal_handle_.reset();
      nav_active_ = false;
    }

    for (int id : ids) {
      if (rooms_.count(id) > 0) {
        room_queue_.push_back(id);
      }
    }

    dispatchNextQueuedRoom();
  }

  void startCustomPoseGoal(double x, double y, double yaw)
  {
    room_queue_.clear();
    if (active_goal_handle_) {
      action_client_->async_cancel_goal(active_goal_handle_);
      active_goal_handle_.reset();
      nav_active_ = false;
    }

    std::ostringstream name_oss;
    name_oss << std::fixed << std::setprecision(2) << "Custom (" << x << ", " << y << ")";
    RoomInfo custom_target{0, name_oss.str(), x, y, yaw};
    sendPoseGoal(custom_target);
  }

  void dispatchNextQueuedRoom()
  {
    if (current_mode_ != ControlMode::AUTO || room_queue_.empty()) {
      return;
    }

    const int next_id = room_queue_.front();
    room_queue_.pop_front();

    auto it = rooms_.find(next_id);
    if (it == rooms_.end()) {
      RCLCPP_WARN(this->get_logger(), "Room %d is not defined.", next_id);
      return;
    }

    sendPoseGoal(it->second);
  }

  void sendPoseGoal(const RoomInfo & target)
  {
    if (!action_client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_ERROR(this->get_logger(), "Nav2 navigate_to_pose action server not available!");
      ++goal_sequence_id_;
      nav_state_ = "FAILED";
      status_message_ = "Nav2 action server unavailable";
      room_queue_.clear();
      publishStatus();
      return;
    }

    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.header.stamp = this->now();
    goal_msg.pose.pose.position.x = target.x;
    goal_msg.pose.pose.position.y = target.y;
    goal_msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, target.yaw);
    goal_msg.pose.pose.orientation = tf2::toMsg(q);

    active_room_id_ = target.id;
    active_room_name_ = target.name;
    target_x_ = target.x;
    target_y_ = target.y;
    distance_remaining_ = 0.0;
    nav_active_ = true;
    nav_state_ = "NAVIGATING";
    const std::string target_label = (target.id > 0)
      ? ("Room " + std::to_string(target.id) + " - " + target.name)
      : target.name;
    status_message_ = "Navigating to " + target_label;

    // Re-assert active controller & planner before dispatching goal to Nav2 BT
    publishAlgorithmSelection();

    const uint64_t seq_id = ++goal_sequence_id_;

    RCLCPP_INFO(this->get_logger(),
      "Sending goal #%lu %s [%s + %s]: x=%.2f, y=%.2f, yaw=%.2f",
      static_cast<unsigned long>(seq_id), target_label.c_str(),
      active_planner_.c_str(), active_controller_.c_str(),
      target.x, target.y, target.yaw);

    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

    send_goal_options.goal_response_callback =
      [this, seq_id, target_label](const GoalHandleNavigateToPose::SharedPtr & goal_handle) {
        if (seq_id != goal_sequence_id_) {
          return;
        }
        if (!goal_handle) {
          RCLCPP_ERROR(this->get_logger(), "Goal for %s was rejected by Nav2", target_label.c_str());
          nav_active_ = false;
          nav_state_ = "FAILED";
          status_message_ = "Goal rejected for " + target_label;
          publishStatus();
          return;
        }
        active_goal_handle_ = goal_handle;
        RCLCPP_INFO(this->get_logger(), "Goal accepted by Nav2 for %s", target_label.c_str());
      };

    send_goal_options.feedback_callback =
      [this, seq_id](
        GoalHandleNavigateToPose::SharedPtr,
        const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
        if (seq_id != goal_sequence_id_) {
          return;
        }
        distance_remaining_ = feedback->distance_remaining;
      };

    send_goal_options.result_callback =
      [this, seq_id, target_label](const GoalHandleNavigateToPose::WrappedResult & result) {
        if (seq_id != goal_sequence_id_) {
          return;
        }
        active_goal_handle_.reset();
        nav_active_ = false;

        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            distance_remaining_ = 0.0;
            nav_state_ = "SUCCEEDED";
            status_message_ = "Arrived at " + target_label;
            RCLCPP_INFO(this->get_logger(), "%s", status_message_.c_str());
            publishStatus();
            if (!room_queue_.empty() && current_mode_ == ControlMode::AUTO) {
              dispatchNextQueuedRoom();
            }
            break;
          case rclcpp_action::ResultCode::CANCELED:
            nav_state_ = "CANCELED";
            status_message_ = "Navigation to " + target_label + " canceled";
            RCLCPP_WARN(this->get_logger(), "%s", status_message_.c_str());
            publishStatus();
            break;
          default:
            nav_state_ = "FAILED";
            status_message_ = "Failed to reach " + target_label;
            RCLCPP_WARN(this->get_logger(), "%s", status_message_.c_str());
            publishStatus();
            break;
        }
      };

    action_client_->async_send_goal(goal_msg, send_goal_options);
    publishStatus();
  }

  void processKeyboard()
  {
    const int c = pollKeyboard();
    if (c == -1) {
      return;
    }

    if (c == 'q' || c == 't' || c == 'v' || c == 'o' || c == 'x' || c == 'c') {
      handleModeCommand(static_cast<char>(c));
      return;
    }

    if (c == ' ') {
      handleModeCommand('x');
      return;
    }

    // Safety interlock: block manual movement keys when not in TELEOP mode (e.g., AUTO navigation)
    if (c == 'w' || c == 'W' || c == 's' || c == 'S' ||
      c == 'a' || c == 'A' || c == 'd' || c == 'D')
    {
      if (current_mode_ != ControlMode::TELEOP) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1500,
          "[INTERLOCK] Manual control blocked in %s mode. Press 't' (TELEOP) or 'x'/Space (E-STOP) first.",
          modeToString(current_mode_).c_str());
        return;
      }
    }

    if (c == 'p' || c == 'P') {
      active_controller_ = (active_controller_ == "DWB") ? "PurePursuit" : "DWB";
      publishAlgorithmSelection();
      status_message_ = "Switched Local Controller to " + active_controller_;
      RCLCPP_INFO(this->get_logger(), "[KEY] Local Controller -> %s", active_controller_.c_str());
      publishStatus();
      return;
    }

    if (c == 'g' || c == 'G') {
      active_planner_ = (active_planner_ == "AStar") ? "Dijkstra" : "AStar";
      publishAlgorithmSelection();
      status_message_ = "Switched Global Planner to " + active_planner_;
      RCLCPP_INFO(this->get_logger(), "[KEY] Global Planner -> %s", active_planner_.c_str());
      publishStatus();
      return;
    }

    if (current_mode_ == ControlMode::TELEOP) {
      constexpr double kLinStep = 0.08;
      constexpr double kAngStep = 0.25;
      constexpr double kMaxLin = 0.48;
      constexpr double kMaxAng = 1.80;
      switch (c) {
        case 'w':
        case 'W':
          kb_linear_vel_ = std::min(kMaxLin, kb_linear_vel_ + kLinStep);
          kb_teleop_active_ = true;
          break;
        case 's':
        case 'S':
          kb_linear_vel_ = std::max(-kMaxLin, kb_linear_vel_ - kLinStep);
          kb_teleop_active_ = true;
          break;
        case 'a':
        case 'A':
          kb_angular_vel_ = std::min(kMaxAng, kb_angular_vel_ + kAngStep);
          kb_teleop_active_ = true;
          break;
        case 'd':
        case 'D':
          kb_angular_vel_ = std::max(-kMaxAng, kb_angular_vel_ - kAngStep);
          kb_teleop_active_ = true;
          break;
        default:
          break;
      }
      if (kb_teleop_active_) {
        RCLCPP_INFO(this->get_logger(), "[TELEOP] lin=%.2f m/s, ang=%.2f rad/s",
          kb_linear_vel_, kb_angular_vel_);
      }
    } else if (current_mode_ == ControlMode::AUTO) {
      if (c >= '0' && c <= '9') {
        startRoomRequest(c - '0');
      }
    }
  }

  void runWallFollowStep()
  {
    double front_dist = 100.0;
    bool turn_left = true;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      front_dist = front_distance_;
      turn_left = prefer_left_turn_;
    }

    const auto now = this->now();
    geometry_msgs::msg::Twist cmd;

    switch (avoid_phase_) {
      case AvoidPhase::FORWARD:
        if (front_dist < safety_distance_) {
          avoid_phase_ = AvoidPhase::BACKWARD;
          phase_start_time_ = now;
          avoid_turn_sign_ = turn_left ? 1.0 : -1.0;
          status_message_ = "Obstacle detected! Backing up...";
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[WALL_FOLLOW] Obstacle at %.2fm -> backing up & turning %s",
            front_dist, turn_left ? "LEFT" : "RIGHT");
        } else {
          cmd.linear.x = forward_speed_;
          cmd.angular.z = 0.0;
        }
        break;

      case AvoidPhase::BACKWARD:
        if ((now - phase_start_time_).seconds() >= 0.7) {
          avoid_phase_ = AvoidPhase::ROTATE;
          phase_start_time_ = now;
          status_message_ = "Obstacle avoidance: rotating clear...";
        } else {
          cmd.linear.x = back_speed_;
          cmd.angular.z = 0.0;
        }
        break;

      case AvoidPhase::ROTATE:
        if ((now - phase_start_time_).seconds() >= 1.4 && front_dist >= safety_distance_) {
          avoid_phase_ = AvoidPhase::FORWARD;
          status_message_ = "Path clear -> moving forward";
        } else {
          cmd.linear.x = 0.0;
          cmd.angular.z = avoid_turn_sign_ * turn_speed_;
        }
        break;
    }

    vel_pub_->publish(cmd);
  }

  void controlLoop()
  {
    processKeyboard();

    if (current_mode_ == ControlMode::TELEOP) {
      if (kb_teleop_active_) {
        geometry_msgs::msg::Twist twist;
        twist.linear.x = kb_linear_vel_;
        twist.angular.z = kb_angular_vel_;
        vel_pub_->publish(twist);
      }
    } else if (current_mode_ == ControlMode::WALL_FOLLOW) {
      runWallFollowStep();
    }
  }

  void publishStatus()
  {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    oss << "{"
        << "\"mode\":\"" << modeToString(current_mode_) << "\","
        << "\"state\":\"" << escapeJson(nav_state_) << "\","
        << "\"goal_seq\":" << goal_sequence_id_ << ","
        << "\"planner\":\"" << escapeJson(active_planner_) << "\","
        << "\"controller\":\"" << escapeJson(active_controller_) << "\","
        << "\"room\":" << active_room_id_ << ","
        << "\"room_name\":\"" << escapeJson(active_room_name_) << "\","
        << "\"target_x\":" << target_x_ << ","
        << "\"target_y\":" << target_y_ << ","
        << "\"distance_remaining\":" << distance_remaining_ << ","
        << "\"queued_count\":" << room_queue_.size() << ","
        << "\"queued_rooms\":[";
    for (size_t i = 0; i < room_queue_.size(); ++i) {
      if (i > 0) {
        oss << ",";
      }
      oss << room_queue_[i];
    }
    oss << "],"
        << "\"message\":\"" << escapeJson(status_message_) << "\""
        << "}";

    std_msgs::msg::String msg;
    msg.data = oss.str();
    status_pub_->publish(msg);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr controller_sel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr planner_sel_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr room_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr room_seq_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr custom_goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr controller_req_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr planner_req_sub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
  GoalHandleNavigateToPose::SharedPtr active_goal_handle_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::map<int, RoomInfo> rooms_;
  std::deque<int> room_queue_;
  uint64_t goal_sequence_id_{0};

  ControlMode current_mode_{ControlMode::TELEOP};
  AvoidPhase avoid_phase_{AvoidPhase::FORWARD};
  rclcpp::Time phase_start_time_{0, 0, RCL_ROS_TIME};
  double avoid_turn_sign_{1.0};

  std::mutex scan_mutex_;
  double front_distance_{100.0};
  bool prefer_left_turn_{true};

  double safety_distance_{0.50};
  double forward_speed_{0.18};
  double turn_speed_{0.55};
  double back_speed_{-0.10};
  bool enable_keyboard_{true};
  bool tty_enabled_{false};
  struct termios oldt_{};
  struct termios newt_{};

  double kb_linear_vel_{0.0};
  double kb_angular_vel_{0.0};
  bool kb_teleop_active_{false};

  bool nav_active_{false};
  int active_room_id_{-1};
  std::string active_room_name_;
  std::string active_controller_{"DWB"};
  std::string active_planner_{"AStar"};
  double target_x_{0.0};
  double target_y_{0.0};
  double distance_remaining_{0.0};
  std::string nav_state_{"IDLE"};
  std::string status_message_{"Ready in TELEOP (manual) mode. Use WASD/Arrows, or switch to AUTO / use AI Agent."};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<EndOfTermNavigationNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
