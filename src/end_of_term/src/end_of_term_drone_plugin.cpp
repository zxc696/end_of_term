#include <algorithm>
#include <cmath>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Time.hh>
#include <gazebo/msgs/msgs.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/transport/Node.hh>
#include <gazebo/transport/Subscriber.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Quaternion.hh>
#include <ignition/math/Vector3.hh>

#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace gazebo
{

struct WindowPortal
{
  std::string id;
  std::string name;
  // axis == 'y': plane y = coord, span x in [span_min, span_max]
  // axis == 'x': plane x = coord, span y in [span_min, span_max]
  char axis;
  double coord;
  double span_min;
  double span_max;
  double z_min;
  double z_max;
  // +1 means moving to coord+ is OUTDOOR; -1 means moving to coord- is OUTDOOR
  int outdoor_sign;
};

class EndOfTermDronePlugin : public ModelPlugin
{
public:
  EndOfTermDronePlugin() = default;
  ~EndOfTermDronePlugin() override
  {
    update_connection_.reset();
    if (gz_contact_sub_) {
      gz_contact_sub_.reset();
    }
    if (gz_node_) {
      gz_node_->Fini();
    }
  }

  void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) override
  {
    model_ = _model;
    world_ = model_->GetWorld();
    ros_node_ = gazebo_ros::Node::Get(_sdf);

    // Configurable SDF parameters
    if (_sdf->HasElement("base_link_name")) {
      base_link_name_ = _sdf->Get<std::string>("base_link_name");
    }
    if (_sdf->HasElement("max_wall_height")) {
      max_wall_height_ = _sdf->Get<double>("max_wall_height");
    }
    if (_sdf->HasElement("drone_half_height")) {
      drone_half_height_ = _sdf->Get<double>("drone_half_height");
    }
    if (_sdf->HasElement("min_flight_z")) {
      min_flight_z_ = _sdf->Get<double>("min_flight_z");
    }
    if (_sdf->HasElement("takeoff_altitude")) {
      takeoff_altitude_ = _sdf->Get<double>("takeoff_altitude");
    }
    if (_sdf->HasElement("max_xy_speed")) {
      max_xy_speed_ = _sdf->Get<double>("max_xy_speed");
    }
    if (_sdf->HasElement("max_z_speed")) {
      max_z_speed_ = _sdf->Get<double>("max_z_speed");
    }
    if (_sdf->HasElement("max_yaw_rate")) {
      max_yaw_rate_ = _sdf->Get<double>("max_yaw_rate");
    }
    if (_sdf->HasElement("geofence_x")) {
      geofence_x_ = _sdf->Get<double>("geofence_x");
    }
    if (_sdf->HasElement("geofence_y")) {
      geofence_y_ = _sdf->Get<double>("geofence_y");
    }
    if (_sdf->HasElement("start_airborne")) {
      start_airborne_ = _sdf->Get<bool>("start_airborne");
    }
    if (_sdf->HasElement("odometry_frame")) {
      odom_frame_ = _sdf->Get<std::string>("odometry_frame");
    }
    if (_sdf->HasElement("robot_base_frame")) {
      robot_base_frame_ = _sdf->Get<std::string>("robot_base_frame");
    }

    max_center_z_ = std::max(min_flight_z_, max_wall_height_ - drone_half_height_);

    base_link_ = model_->GetLink(base_link_name_);
    if (!base_link_) {
      RCLCPP_ERROR(
        ros_node_->get_logger(),
        "EndOfTermDronePlugin: base_link '%s' not found!", base_link_name_.c_str());
      return;
    }

    // Grab spinning rotor joints (visual propellers)
    const std::vector<std::string> rotor_names = {
      "rotor_fl_joint", "rotor_fr_joint", "rotor_rl_joint", "rotor_rr_joint"
    };
    for (const auto & jname : rotor_names) {
      auto j = model_->GetJoint(jname);
      if (j) {
        rotor_joints_.push_back(j);
      }
    }

    // Compute total model mass (base_link + tiny rotor links)
    total_mass_ = 0.0;
    for (const auto & link : model_->GetLinks()) {
      if (link && link->GetInertial()) {
        total_mass_ += link->GetInertial()->Mass();
      }
    }
    if (total_mass_ <= 0.01) {
      total_mass_ = 1.0;
    }

    const auto init_pose = model_->WorldPose();
    prev_pos_ = init_pose.Pos();
    have_prev_pos_ = true;

    if (start_airborne_) {
      armed_ = true;
      flight_state_ = "HOVERING";
      target_z_ = std::clamp(init_pose.Pos().Z(), min_flight_z_, max_center_z_);
      if (target_z_ < 0.30) {
        target_z_ = std::clamp(takeoff_altitude_, min_flight_z_, max_center_z_);
        flight_state_ = "TAKING_OFF";
      }
    } else {
      armed_ = false;
      flight_state_ = "LANDED";
      target_z_ = drone_half_height_;
    }

    initWindowPortals();

    // Register Gazebo ContactManager filter on drone's base collision for real-time wall detection
    gz_node_.reset(new transport::Node());
    gz_node_->Init(world_->Name());
    auto cols = base_link_->GetCollisions();
    std::vector<std::string> col_names;
    for (const auto & c : cols) {
      if (c) {
        col_names.push_back(c->GetScopedName());
      }
    }
    if (!col_names.empty() && world_->Physics() && world_->Physics()->GetContactManager()) {
      std::string filter_topic =
        world_->Physics()->GetContactManager()->CreateFilter(
          "end_of_term_drone_contacts", col_names);
      gz_contact_sub_ = gz_node_->Subscribe(
        filter_topic, &EndOfTermDronePlugin::OnContacts, this);
      RCLCPP_INFO(
        ros_node_->get_logger(),
        "Drone contact filter active on %zu collision(s): %s",
        col_names.size(), filter_topic.c_str());
    }

    // ROS 2 Publishers & Subscribers (namespaced via SDF <ros><namespace>/drone</namespace>)
    odom_pub_ = ros_node_->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    status_pub_ = ros_node_->create_publisher<std_msgs::msg::String>("status", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(ros_node_);

    cmd_vel_body_sub_ = ros_node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      std::bind(&EndOfTermDronePlugin::onCmdVelBody, this, std::placeholders::_1));

    cmd_vel_world_sub_ = ros_node_->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel_world", 10,
      std::bind(&EndOfTermDronePlugin::onCmdVelWorld, this, std::placeholders::_1));

    command_sub_ = ros_node_->create_subscription<std_msgs::msg::String>(
      "command", 10,
      std::bind(&EndOfTermDronePlugin::onCommand, this, std::placeholders::_1));

    last_update_time_ = world_->SimTime();
    last_odom_pub_time_ = last_update_time_;
    last_status_pub_time_ = last_update_time_;

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&EndOfTermDronePlugin::OnUpdate, this, std::placeholders::_1));

    RCLCPP_INFO(
      ros_node_->get_logger(),
      "EndOfTermDronePlugin loaded: mass=%.2fkg, max_wall_height=%.2fm, max_center_z=%.2fm, start_airborne=%s",
      total_mass_, max_wall_height_, max_center_z_, start_airborne_ ? "true" : "false");
  }

private:
  void initWindowPortals()
  {
    // Exact open window rectangles from turtlebot3_house/model.sdf (z in [0.50, 1.70])
    windows_ = {
      {"N1", "北客廳左窗 (N1)", 'y',  5.275, -4.85, -2.75, 0.50, 1.70, +1},
      {"N2", "北客廳右窗 (N2)", 'y',  5.275, -2.40, -0.15, 0.50, 1.70, +1},
      {"W1", "儲藏室下窗 (W1)", 'x', -7.500, -3.35, -2.10, 0.50, 1.70, -1},
      {"W2", "儲藏室上窗 (W2)", 'x', -7.500, -1.00,  0.45, 0.50, 1.70, -1},
      {"W3", "左上臥室窗 (W3)", 'x', -7.500,  1.80,  3.15, 0.50, 1.70, -1},
      {"E1", "餐廳下窗 (E1)",   'x',  7.500, -4.75, -3.40, 0.50, 1.70, +1},
      {"E2", "餐廳上窗 (E2)",   'x',  7.500, -2.15, -0.45, 0.50, 1.70, +1},
      {"E3", "右上大廳窗 (E3)", 'x',  7.500,  1.25,  3.90, 0.50, 1.70, +1},
    };
  }

  static std::string simplifyCollisionName(const std::string & scoped)
  {
    // Convert e.g. "turtlebot3_house::Wall_83::Wall_83_Collision_4" -> "Wall_83"
    auto pos = scoped.find("Wall_");
    if (pos != std::string::npos) {
      auto end = scoped.find("::", pos);
      if (end != std::string::npos) {
        return scoped.substr(pos, end - pos);
      }
      return scoped.substr(pos);
    }
    auto last_sep = scoped.rfind("::");
    if (last_sep != std::string::npos) {
      return scoped.substr(last_sep + 2);
    }
    return scoped;
  }

  void OnContacts(ConstContactsPtr & _msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!_msg) {
      return;
    }

    const auto now = world_->SimTime();
    const auto drone_pos = base_link_->WorldPose().Pos();

    bool found_non_ground = false;
    bool found_ground = false;
    std::string hit_name;
    std::vector<ignition::math::Vector3d> dirs;

    for (int i = 0; i < _msg->contact_size(); ++i) {
      const auto & c = _msg->contact(i);
      const std::string & c1 = c.collision1();
      const std::string & c2 = c.collision2();

      std::string other;
      if (c1.find("drone") != std::string::npos || c1.find("end_of_term_drone") != std::string::npos) {
        other = c2;
      } else {
        other = c1;
      }

      if (other.find("ground_plane") != std::string::npos) {
        found_ground = true;
        continue;
      }

      found_non_ground = true;
      if (hit_name.empty()) {
        hit_name = simplifyCollisionName(other);
      }

      for (int j = 0; j < c.position_size(); ++j) {
        const auto & p = c.position(j);
        ignition::math::Vector3d v(p.x() - drone_pos.X(), p.y() - drone_pos.Y(), p.z() - drone_pos.Z());
        if (v.Length() > 1e-4) {
          dirs.push_back(v.Normalized());
        }
      }
    }

    ground_contact_ = found_ground;
    if (found_non_ground) {
      last_contact_time_ = now;
      contact_name_ = hit_name;
      contact_dirs_ = std::move(dirs);
    }
  }

  void onCmdVelBody(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cmd_vx_ = std::clamp(msg->linear.x, -max_xy_speed_, max_xy_speed_);
    cmd_vy_ = std::clamp(msg->linear.y, -max_xy_speed_, max_xy_speed_);
    cmd_vz_ = std::clamp(msg->linear.z, -max_z_speed_, max_z_speed_);
    cmd_yaw_rate_ = std::clamp(msg->angular.z, -max_yaw_rate_, max_yaw_rate_);
    cmd_is_world_frame_ = false;
    last_cmd_time_ = world_->SimTime();

    const bool has_motion =
      (std::abs(cmd_vx_) > 1e-3 || std::abs(cmd_vy_) > 1e-3 ||
      std::abs(cmd_vz_) > 1e-3 || std::abs(cmd_yaw_rate_) > 1e-3);

    if (has_motion) {
      auto_target_active_ = false;
      if (!armed_ && cmd_vz_ > 0.05) {
        armed_ = true;
        flight_state_ = "FLYING";
        target_z_ = std::max(base_link_->WorldPose().Pos().Z(), min_flight_z_);
      }
    }
  }

  void onCmdVelWorld(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cmd_vx_ = std::clamp(msg->linear.x, -max_xy_speed_, max_xy_speed_);
    cmd_vy_ = std::clamp(msg->linear.y, -max_xy_speed_, max_xy_speed_);
    cmd_vz_ = std::clamp(msg->linear.z, -max_z_speed_, max_z_speed_);
    cmd_yaw_rate_ = std::clamp(msg->angular.z, -max_yaw_rate_, max_yaw_rate_);
    cmd_is_world_frame_ = true;
    last_cmd_time_ = world_->SimTime();

    const bool has_motion =
      (std::abs(cmd_vx_) > 1e-3 || std::abs(cmd_vy_) > 1e-3 ||
      std::abs(cmd_vz_) > 1e-3 || std::abs(cmd_yaw_rate_) > 1e-3);

    if (has_motion) {
      auto_target_active_ = false;
      if (!armed_ && cmd_vz_ > 0.05) {
        armed_ = true;
        flight_state_ = "FLYING";
        target_z_ = std::max(base_link_->WorldPose().Pos().Z(), min_flight_z_);
      }
    }
  }

  void onCommand(const std_msgs::msg::String::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::string raw = msg->data;
    // Trim whitespace
    raw.erase(0, raw.find_first_not_of(" \t\r\n"));
    if (!raw.empty()) {
      raw.erase(raw.find_last_not_of(" \t\r\n") + 1);
    }
    if (raw.empty()) {
      return;
    }

    std::string lower = raw;
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);

    if (lower == "takeoff") {
      armed_ = true;
      auto_target_active_ = false;
      landing_ = false;
      cmd_vx_ = cmd_vy_ = cmd_vz_ = cmd_yaw_rate_ = 0.0;
      target_z_ = std::clamp(takeoff_altitude_, min_flight_z_, max_center_z_);
      flight_state_ = "TAKING_OFF";
      status_msg_ = "起飛中，目標高度 " + formatNum(target_z_) + " m（窗戶穿越中心高度）";
      return;
    }

    if (lower == "land") {
      if (!armed_) {
        flight_state_ = "LANDED";
        status_msg_ = "無人機已停放於地面";
        return;
      }
      auto_target_active_ = false;
      landing_ = true;
      cmd_vx_ = cmd_vy_ = cmd_vz_ = cmd_yaw_rate_ = 0.0;
      flight_state_ = "LANDING";
      status_msg_ = "平穩降落中...";
      return;
    }

    if (lower == "hover" || lower == "stop" || lower == "brake") {
      auto_target_active_ = false;
      landing_ = false;
      cmd_vx_ = cmd_vy_ = cmd_vz_ = cmd_yaw_rate_ = 0.0;
      if (armed_) {
        target_z_ = std::clamp(base_link_->WorldPose().Pos().Z(), min_flight_z_, max_center_z_);
        flight_state_ = "HOVERING";
        status_msg_ = "緊急懸停鎖定高度 " + formatNum(target_z_) + " m";
      }
      return;
    }

    if (lower.rfind("set_alt:", 0) == 0) {
      try {
        double req = std::stod(raw.substr(8));
        // Interpret >= max_wall_height - 0.05 as climbing flush to tallest wall top (2.50m)
        double desired_center = req;
        if (req >= max_wall_height_ - 0.001) {
          desired_center = max_center_z_;
        }
        armed_ = true;
        landing_ = false;
        cmd_vz_ = 0.0;
        target_z_ = std::clamp(desired_center, min_flight_z_, max_center_z_);
        if (auto_target_active_) {
          auto_target_.Z(target_z_);
        }
        flight_state_ = "FLYING";
        if (req >= max_wall_height_ - 0.001) {
          status_msg_ = "爬升至最高牆面高度上限（機頂 2.50 m / 中心 " + formatNum(max_center_z_) + " m）";
        } else {
          status_msg_ = "調整目標高度至 " + formatNum(target_z_) + " m";
        }
      } catch (...) {
        RCLCPP_WARN(ros_node_->get_logger(), "Invalid set_alt command: '%s'", raw.c_str());
      }
      return;
    }

    if (lower.rfind("goto:", 0) == 0) {
      // Format: goto:x,y or goto:x,y,z
      try {
        std::string coords = raw.substr(5);
        std::stringstream ss(coords);
        std::string tok;
        std::vector<double> vals;
        while (std::getline(ss, tok, ',')) {
          vals.push_back(std::stod(tok));
        }
        if (vals.size() >= 2) {
          double gx = std::clamp(vals[0], -geofence_x_, geofence_x_);
          double gy = std::clamp(vals[1], -geofence_y_, geofence_y_);
          double gz = (vals.size() >= 3)
            ? std::clamp(vals[2], min_flight_z_, max_center_z_)
            : std::clamp(target_z_, min_flight_z_, max_center_z_);
          armed_ = true;
          landing_ = false;
          auto_target_ = ignition::math::Vector3d(gx, gy, gz);
          target_z_ = gz;
          auto_target_active_ = true;
          auto_blocked_ticks_ = 0;
          flight_state_ = "AUTO_GOTO";
          status_msg_ = "飛往目標 (" + formatNum(gx) + ", " + formatNum(gy) + ", z=" + formatNum(gz) + "m)";
        }
      } catch (...) {
        RCLCPP_WARN(ros_node_->get_logger(), "Invalid goto command: '%s'", raw.c_str());
      }
      return;
    }

    if (lower.rfind("set_yaw:", 0) == 0) {
      try {
        double deg = std::stod(raw.substr(8));
        auto_yaw_rad_ = deg * M_PI / 180.0;
        auto_yaw_active_ = true;
      } catch (...) {
      }
      return;
    }
  }

  static std::string formatNum(double v)
  {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << v;
    return oss.str();
  }

  static double normalizeAngle(double a)
  {
    while (a > M_PI) {a -= 2.0 * M_PI;}
    while (a < -M_PI) {a += 2.0 * M_PI;}
    return a;
  }

  void checkWindowCrossing(const ignition::math::Vector3d & prev, const ignition::math::Vector3d & cur)
  {
    for (const auto & w : windows_) {
      if (cur.Z() < w.z_min + 0.02 || cur.Z() > w.z_max - 0.02) {
        continue;
      }
      bool crossed = false;
      bool going_out = false;
      if (w.axis == 'y') {
        if (cur.X() >= w.span_min && cur.X() <= w.span_max) {
          if ((prev.Y() < w.coord && cur.Y() >= w.coord) ||
            (prev.Y() > w.coord && cur.Y() <= w.coord))
          {
            crossed = true;
            going_out = ((cur.Y() - prev.Y()) * w.outdoor_sign > 0.0);
          }
        }
      } else {
        if (cur.Y() >= w.span_min && cur.Y() <= w.span_max) {
          if ((prev.X() < w.coord && cur.X() >= w.coord) ||
            (prev.X() > w.coord && cur.X() <= w.coord))
          {
            crossed = true;
            going_out = ((cur.X() - prev.X()) * w.outdoor_sign > 0.0);
          }
        }
      }
      if (crossed) {
        window_cross_count_++;
        last_window_crossed_ = w.name + (going_out ? " (飛出室外)" : " (飛入室內)");
        last_window_cross_time_ = world_->SimTime();
        status_msg_ = "成功穿越窗戶：" + last_window_crossed_;
        RCLCPP_INFO(
          ros_node_->get_logger(),
          "Drone crossed window %s -> %s at (%.2f, %.2f, %.2f)",
          w.id.c_str(), going_out ? "OUTDOOR" : "INDOOR", cur.X(), cur.Y(), cur.Z());
      }
    }
  }

  static bool isIndoor(const ignition::math::Vector3d & pos)
  {
    // House exterior envelope: x in [-7.50, 7.50], y in [-5.275, 5.275]
    return (pos.X() > -7.50 && pos.X() < 7.50 && pos.Y() > -5.275 && pos.Y() < 5.275);
  }

  void spinRotors(double omega)
  {
    for (size_t i = 0; i < rotor_joints_.size(); ++i) {
      if (rotor_joints_[i]) {
        const double sign = (i % 2 == 0) ? 1.0 : -1.0;
        rotor_joints_[i]->SetVelocity(0, sign * omega);
      }
    }
  }

  void OnUpdate(const common::UpdateInfo & _info)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const common::Time now = _info.simTime;
    double dt = (now - last_update_time_).Double();
    if (dt <= 0.0 || dt > 0.1) {
      dt = 0.001;
    }
    last_update_time_ = now;

    const auto pose = base_link_->WorldPose();
    const auto pos = pose.Pos();
    const auto rot = pose.Rot();
    const double roll = rot.Roll();
    const double pitch = rot.Pitch();
    const double yaw = rot.Yaw();

    const auto lin_vel = base_link_->WorldLinearVel();
    const auto ang_vel = base_link_->WorldAngularVel();
    const auto ang_vel_body = base_link_->RelativeAngularVel();

    if (have_prev_pos_) {
      checkWindowCrossing(prev_pos_, pos);
    }
    prev_pos_ = pos;
    have_prev_pos_ = true;

    // Wall contact active within recent 60 ms window
    const bool wall_contact = (now - last_contact_time_).Double() < 0.06;
    if (!wall_contact) {
      contact_name_.clear();
      contact_dirs_.clear();
    }

    // Watchdog: zero manual velocity commands after 0.35s silence
    const bool cmd_fresh = (now - last_cmd_time_).Double() < 0.35;
    double vx_in = cmd_fresh ? cmd_vx_ : 0.0;
    double vy_in = cmd_fresh ? cmd_vy_ : 0.0;
    double vz_in = cmd_fresh ? cmd_vz_ : 0.0;
    double yaw_rate_in = cmd_fresh ? cmd_yaw_rate_ : 0.0;

    // 1. Handle LANDED / DISARMED state
    if (!armed_) {
      flight_state_ = "LANDED";
      ceiling_limited_ = false;
      spinRotors(0.0);
      // Gentle upright damping on ground so it sits neatly
      const double tau_x = 1.5 * (0.0 - roll) - 0.4 * ang_vel_body.X();
      const double tau_y = 1.5 * (0.0 - pitch) - 0.4 * ang_vel_body.Y();
      base_link_->AddRelativeTorque(ignition::math::Vector3d(tau_x, tau_y, -0.3 * ang_vel_body.Z()));
      publishOutputs(now, pose, lin_vel, ang_vel, wall_contact);
      return;
    }

    // 2. Compute desired world-frame velocity (vx_des, vy_des, vz_des, yaw_rate_des)
    double vx_des = 0.0;
    double vy_des = 0.0;
    double vz_des = 0.0;
    double yaw_rate_des = yaw_rate_in;

    if (landing_) {
      flight_state_ = "LANDING";
      vx_des = 0.0;
      vy_des = 0.0;
      vz_des = -0.45;
      if (ground_contact_ || pos.Z() <= drone_half_height_ + 0.025) {
        armed_ = false;
        landing_ = false;
        flight_state_ = "LANDED";
        target_z_ = drone_half_height_;
        status_msg_ = "已安全降落於地面";
        spinRotors(0.0);
        publishOutputs(now, pose, lin_vel, ang_vel, wall_contact);
        return;
      }
    } else if (auto_target_active_) {
      const double dx = auto_target_.X() - pos.X();
      const double dy = auto_target_.Y() - pos.Y();
      const double dz = auto_target_.Z() - pos.Z();
      const double dist_xy = std::hypot(dx, dy);

      if (dist_xy < 0.12 && std::abs(dz) < 0.08) {
        auto_target_active_ = false;
        flight_state_ = "HOVERING";
        target_z_ = std::clamp(auto_target_.Z(), min_flight_z_, max_center_z_);
        status_msg_ = "已抵達目標點，空中懸停中";
      } else {
        const double speed = std::min(1.05, 1.35 * dist_xy);
        if (dist_xy > 0.05) {
          vx_des = (dx / dist_xy) * speed;
          vy_des = (dy / dist_xy) * speed;
          const double desired_yaw = std::atan2(dy, dx);
          const double yaw_err = normalizeAngle(desired_yaw - yaw);
          yaw_rate_des = std::clamp(1.8 * yaw_err, -max_yaw_rate_, max_yaw_rate_);
        }
        vz_des = std::clamp(2.2 * dz, -max_z_speed_, max_z_speed_);
        flight_state_ = "AUTO_GOTO";

        // Abort auto-goto cleanly if a solid wall blocks progress
        if (wall_contact && dist_xy > 0.25) {
          auto_blocked_ticks_++;
          if (auto_blocked_ticks_ > 350) {
            auto_target_active_ = false;
            flight_state_ = "HOVERING";
            target_z_ = std::clamp(pos.Z(), min_flight_z_, max_center_z_);
            status_msg_ = "航線遭牆壁阻擋 (" + contact_name_ + ")，已自動停止並懸停（無法穿牆）";
            vx_des = vy_des = vz_des = yaw_rate_des = 0.0;
          }
        } else {
          auto_blocked_ticks_ = std::max(0, auto_blocked_ticks_ - 2);
        }
      }
    } else {
      // Manual flight control (Body frame or World frame)
      if (cmd_is_world_frame_) {
        vx_des = vx_in;
        vy_des = vy_in;
      } else {
        const double cy = std::cos(yaw);
        const double sy = std::sin(yaw);
        vx_des = vx_in * cy - vy_in * sy;
        vy_des = vx_in * sy + vy_in * cy;
      }

      if (auto_yaw_active_) {
        if (std::abs(yaw_rate_in) > 1e-3) {
          auto_yaw_active_ = false;
        } else {
          const double yaw_err = normalizeAngle(auto_yaw_rad_ - yaw);
          if (std::abs(yaw_err) < 0.03) {
            auto_yaw_active_ = false;
          } else {
            yaw_rate_des = std::clamp(2.0 * yaw_err, -max_yaw_rate_, max_yaw_rate_);
          }
        }
      }

      if (std::abs(vz_in) > 1e-3) {
        vz_des = vz_in;
        target_z_ = std::clamp(pos.Z() + vz_in * 0.08, min_flight_z_, max_center_z_);
      } else {
        const double z_err = target_z_ - pos.Z();
        vz_des = std::clamp(2.8 * z_err, -max_z_speed_, max_z_speed_);
      }

      const double spd_xy = std::hypot(vx_des, vy_des);
      if (flight_state_ == "TAKING_OFF" && std::abs(target_z_ - pos.Z()) < 0.08) {
        flight_state_ = "HOVERING";
        status_msg_ = "空中懸停中（窗戶可穿越高度帶）";
      } else if (spd_xy > 0.04 || std::abs(vz_in) > 0.04 || std::abs(yaw_rate_des) > 0.04) {
        flight_state_ = "FLYING";
      } else if (flight_state_ != "TAKING_OFF") {
        flight_state_ = "HOVERING";
      }
    }

    // 3. Enforce generous outer safety geofence (allows flying freely outside all house windows)
    if (pos.X() > geofence_x_ && vx_des > 0.0) {vx_des = 0.0;}
    if (pos.X() < -geofence_x_ && vx_des < 0.0) {vx_des = 0.0;}
    if (pos.Y() > geofence_y_ && vy_des > 0.0) {vy_des = 0.0;}
    if (pos.Y() < -geofence_y_ && vy_des < 0.0) {vy_des = 0.0;}

    // 4. Enforce hard floor & TALLEST-WALL CEILING LIMIT (top_z <= max_wall_height_ = 2.50 m)
    ceiling_limited_ = false;
    if (pos.Z() >= max_center_z_ - 0.008) {
      if (vz_des > 0.0 || target_z_ >= max_center_z_ - 0.004) {
        ceiling_limited_ = true;
      }
      if (vz_des > 0.0) {
        vz_des = 0.0;
      }
      target_z_ = std::min(target_z_, max_center_z_);
    }
    if (pos.Z() <= min_flight_z_ && !landing_ && vz_des < 0.0) {
      vz_des = 0.0;
      target_z_ = std::max(target_z_, min_flight_z_);
    }

    // 5. Contact normal projection: prevent sustained inward pushing into walls/sills/headers
    //    while allowing smooth tangential sliding (e.g., sliding cleanly into a window opening!)
    if (wall_contact && !contact_dirs_.empty()) {
      for (const auto & dir : contact_dirs_) {
        // Horizontal wall contact component
        ignition::math::Vector3d horiz(dir.X(), dir.Y(), 0.0);
        if (horiz.Length() > 0.25) {
          horiz.Normalize();
          const double inward = vx_des * horiz.X() + vy_des * horiz.Y();
          if (inward > 0.0) {
            vx_des -= inward * horiz.X();
            vy_des -= inward * horiz.Y();
          }
        }
        // Vertical sill (below) or window/door header (above) contact component
        if (dir.Z() > 0.45 && vz_des > 0.0) {
          vz_des = 0.0;
          target_z_ = std::min(target_z_, pos.Z());
        } else if (dir.Z() < -0.45 && vz_des < 0.0) {
          vz_des = 0.0;
          target_z_ = std::max(target_z_, pos.Z());
        }
      }
    }

    // 6. Force-based PD flight controller (respects 100% of ODE wall/window collision geometry!)
    const double g = std::abs(world_->Gravity().Z());
    const double kp_xy = 12.0;
    const double kp_z = 18.0;
    const double max_f_xy = 16.0;
    const double max_f_z = 18.0;

    double fx = kp_xy * (vx_des - lin_vel.X());
    double fy = kp_xy * (vy_des - lin_vel.Y());
    const double f_xy_mag = std::hypot(fx, fy);
    if (f_xy_mag > max_f_xy) {
      fx *= max_f_xy / f_xy_mag;
      fy *= max_f_xy / f_xy_mag;
    }

    double fz_net = kp_z * (vz_des - lin_vel.Z());
    // Hard restoring cushion if ODE ever nudges z past max_center_z_
    if (pos.Z() > max_center_z_) {
      ceiling_limited_ = true;
      fz_net = std::min(fz_net, -35.0 * (pos.Z() - max_center_z_) - 12.0 * std::max(0.0, lin_vel.Z()));
    }
    fz_net = std::clamp(fz_net, -max_f_z, max_f_z);
    const double fz = total_mass_ * g + fz_net;

    base_link_->AddForce(ignition::math::Vector3d(fx, fy, fz));

    // Hard physical safety cap on upward velocity/Z so drone top can NEVER exceed max_wall_height_ (2.50 m)
    if (pos.Z() >= max_center_z_ && lin_vel.Z() > 0.0) {
      base_link_->SetLinearVel(ignition::math::Vector3d(lin_vel.X(), lin_vel.Y(), 0.0));
    }
    if (pos.Z() > max_center_z_ + 0.01) {
      ignition::math::Pose3d clamped_pose = pose;
      clamped_pose.Pos().Z(max_center_z_);
      model_->SetWorldPose(clamped_pose);
      base_link_->SetLinearVel(ignition::math::Vector3d(lin_vel.X(), lin_vel.Y(), 0.0));
    }

    // 7. Attitude self-leveling PD torque (slight realistic tilt in free air, strictly level at walls)
    double pitch_des = 0.0;
    double roll_des = 0.0;
    if (!wall_contact && !landing_) {
      const double cy = std::cos(yaw);
      const double sy = std::sin(yaw);
      const double v_body_x = vx_des * cy + vy_des * sy;
      const double v_body_y = -vx_des * sy + vy_des * cy;
      pitch_des = std::clamp(0.08 * v_body_x, -0.09, 0.09);
      roll_des = std::clamp(-0.08 * v_body_y, -0.09, 0.09);
    }

    const double tau_roll_body = 4.2 * (roll_des - roll) - 0.85 * ang_vel_body.X();
    const double tau_pitch_body = 4.2 * (pitch_des - pitch) - 0.85 * ang_vel_body.Y();
    const double tau_yaw_body = 1.4 * (yaw_rate_des - ang_vel_body.Z());

    base_link_->AddRelativeTorque(ignition::math::Vector3d(
      std::clamp(tau_roll_body, -3.5, 3.5),
      std::clamp(tau_pitch_body, -3.5, 3.5),
      std::clamp(tau_yaw_body, -2.5, 2.5)));

    // Spin visual propellers proportional to flight activity
    const double prop_speed = 32.0 + 10.0 * std::hypot(vx_des, vy_des) + 6.0 * std::max(0.0, vz_des);
    spinRotors(prop_speed);

    publishOutputs(now, pose, lin_vel, ang_vel, wall_contact);
  }

  static std::string escapeJson(const std::string & s)
  {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
      if (c == '\\') {out += "\\\\";}
      else if (c == '"') {out += "\\\"";}
      else if (c == '\n') {out += "\\n";}
      else {out += c;}
    }
    return out;
  }

  void publishOutputs(
    const common::Time & now,
    const ignition::math::Pose3d & pose,
    const ignition::math::Vector3d & lin_vel,
    const ignition::math::Vector3d & ang_vel,
    bool wall_contact)
  {
    rclcpp::Time stamp(now.sec, now.nsec);

    // 30 Hz Odometry + TF
    if ((now - last_odom_pub_time_).Double() >= (1.0 / 30.0)) {
      last_odom_pub_time_ = now;

      nav_msgs::msg::Odometry odom;
      odom.header.stamp = stamp;
      odom.header.frame_id = odom_frame_;
      odom.child_frame_id = robot_base_frame_;
      odom.pose.pose.position.x = pose.Pos().X();
      odom.pose.pose.position.y = pose.Pos().Y();
      odom.pose.pose.position.z = pose.Pos().Z();
      odom.pose.pose.orientation.x = pose.Rot().X();
      odom.pose.pose.orientation.y = pose.Rot().Y();
      odom.pose.pose.orientation.z = pose.Rot().Z();
      odom.pose.pose.orientation.w = pose.Rot().W();
      odom.twist.twist.linear.x = lin_vel.X();
      odom.twist.twist.linear.y = lin_vel.Y();
      odom.twist.twist.linear.z = lin_vel.Z();
      odom.twist.twist.angular.x = ang_vel.X();
      odom.twist.twist.angular.y = ang_vel.Y();
      odom.twist.twist.angular.z = ang_vel.Z();
      odom_pub_->publish(odom);

      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = stamp;
      tf_msg.header.frame_id = odom_frame_;
      tf_msg.child_frame_id = robot_base_frame_;
      tf_msg.transform.translation.x = pose.Pos().X();
      tf_msg.transform.translation.y = pose.Pos().Y();
      tf_msg.transform.translation.z = pose.Pos().Z();
      tf_msg.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf_msg);
    }

    // 10 Hz JSON status telemetry
    if ((now - last_status_pub_time_).Double() >= 0.10) {
      last_status_pub_time_ = now;

      const double z = pose.Pos().Z();
      const double top_z = std::min(max_wall_height_, z + drone_half_height_);
      const double bottom_z = std::max(0.0, z - drone_half_height_);
      const bool in_window_band = (bottom_z >= 0.505 && top_z <= 1.695);
      const std::string zone = isIndoor(pose.Pos()) ? "INDOOR" : "OUTDOOR";

      std::string display_msg = status_msg_;
      const bool recent_window_cross =
        (window_cross_count_ > 0) && ((now - last_window_cross_time_).Double() < 4.0);
      if (wall_contact) {
        display_msg = "牆面碰撞阻擋 (" + contact_name_ + ")：無法穿牆，請繞道或對準窗戶 (z=0.6~1.6m)";
      } else if (recent_window_cross) {
        display_msg = "成功穿越窗戶：" + last_window_crossed_;
      } else if (ceiling_limited_) {
        display_msg = "已達最高牆面高度上限 (機頂 " + formatNum(max_wall_height_) + " m)，無法再上升";
      } else if (armed_ && flight_state_ == "HOVERING") {
        display_msg = in_window_band
          ? "空中懸停中（位於窗戶可穿越高度帶 0.57~1.63 m）"
          : "空中懸停中（高度 " + formatNum(z) + " m）";
      } else if (armed_ && flight_state_ == "FLYING") {
        display_msg = in_window_band
          ? "飛行中（位於窗戶可穿越高度帶）"
          : "飛行中（機頂高度 " + formatNum(top_z) + " / " + formatNum(max_wall_height_) + " m）";
      }

      std::ostringstream js;
      js << std::fixed << std::setprecision(3)
         << "{"
         << "\"state\":\"" << escapeJson(flight_state_) << "\","
         << "\"armed\":" << (armed_ ? "true" : "false") << ","
         << "\"x\":" << pose.Pos().X() << ","
         << "\"y\":" << pose.Pos().Y() << ","
         << "\"z\":" << z << ","
         << "\"top_z\":" << top_z << ","
         << "\"bottom_z\":" << bottom_z << ","
         << "\"yaw\":" << pose.Rot().Yaw() << ","
         << "\"vx\":" << lin_vel.X() << ","
         << "\"vy\":" << lin_vel.Y() << ","
         << "\"vz\":" << lin_vel.Z() << ","
         << "\"speed_xy\":" << std::hypot(lin_vel.X(), lin_vel.Y()) << ","
         << "\"target_z\":" << target_z_ << ","
         << "\"max_wall_height\":" << max_wall_height_ << ","
         << "\"max_center_z\":" << max_center_z_ << ","
         << "\"ceiling_limited\":" << (ceiling_limited_ ? "true" : "false") << ","
         << "\"wall_contact\":" << (wall_contact ? "true" : "false") << ","
         << "\"contact_name\":\"" << escapeJson(contact_name_) << "\","
         << "\"in_window_band\":" << (in_window_band ? "true" : "false") << ","
         << "\"window_band_min\":0.570,"
         << "\"window_band_max\":1.630,"
         << "\"zone\":\"" << zone << "\","
         << "\"last_window_crossed\":\"" << escapeJson(last_window_crossed_) << "\","
         << "\"window_cross_count\":" << window_cross_count_ << ","
         << "\"auto_target_active\":" << (auto_target_active_ ? "true" : "false") << ","
         << "\"message\":\"" << escapeJson(display_msg) << "\""
         << "}";

      std_msgs::msg::String st_msg;
      st_msg.data = js.str();
      status_pub_->publish(st_msg);
    }
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::LinkPtr base_link_;
  std::vector<physics::JointPtr> rotor_joints_;

  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_body_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_world_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;

  transport::NodePtr gz_node_;
  transport::SubscriberPtr gz_contact_sub_;
  event::ConnectionPtr update_connection_;

  std::mutex mutex_;

  // Parameters
  std::string base_link_name_ = "base_link";
  std::string odom_frame_ = "map";
  std::string robot_base_frame_ = "drone/base_link";
  double max_wall_height_ = 2.50;
  double drone_half_height_ = 0.07;
  double max_center_z_ = 2.43;
  double min_flight_z_ = 0.18;
  double takeoff_altitude_ = 1.10;
  double max_xy_speed_ = 1.80;
  double max_z_speed_ = 1.10;
  double max_yaw_rate_ = 1.80;
  double geofence_x_ = 14.0;
  double geofence_y_ = 12.0;
  bool start_airborne_ = true;
  double total_mass_ = 1.0;

  // Runtime state
  bool armed_ = true;
  bool landing_ = false;
  bool ceiling_limited_ = false;
  bool ground_contact_ = false;
  double target_z_ = 1.10;
  std::string flight_state_ = "HOVERING";
  std::string status_msg_ = "空中懸停中（窗戶可穿越高度帶）";

  // Manual velocity input
  double cmd_vx_ = 0.0;
  double cmd_vy_ = 0.0;
  double cmd_vz_ = 0.0;
  double cmd_yaw_rate_ = 0.0;
  bool cmd_is_world_frame_ = false;
  common::Time last_cmd_time_;

  // Auto target / yaw align
  bool auto_target_active_ = false;
  ignition::math::Vector3d auto_target_{0.0, 0.0, 1.10};
  int auto_blocked_ticks_ = 0;
  bool auto_yaw_active_ = false;
  double auto_yaw_rad_ = 0.0;

  // Contact tracking
  common::Time last_contact_time_;
  std::string contact_name_;
  std::vector<ignition::math::Vector3d> contact_dirs_;

  // Window crossing tracker
  std::vector<WindowPortal> windows_;
  ignition::math::Vector3d prev_pos_{0.0, 0.0, 0.0};
  bool have_prev_pos_ = false;
  std::string last_window_crossed_;
  int window_cross_count_ = 0;
  common::Time last_window_cross_time_;

  common::Time last_update_time_;
  common::Time last_odom_pub_time_;
  common::Time last_status_pub_time_;
};

GZ_REGISTER_MODEL_PLUGIN(EndOfTermDronePlugin)

}  // namespace gazebo
