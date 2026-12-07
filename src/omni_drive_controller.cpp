#include "robochief_ros2_control/omni_drive_controller.hpp"

#include <chrono>
#include <cmath>
#include <string>

#include "controller_interface/helpers.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "robochief_ros2_control/drive_heartbeat.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace robochief_ros2_control {

controller_interface::InterfaceConfiguration
OmniDriveController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto& name : wheel_joint_names_) {
    config.names.push_back(name + "/velocity");
  }
  return config;
}

controller_interface::InterfaceConfiguration
OmniDriveController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto& name : wheel_joint_names_) {
    config.names.push_back(name + "/velocity");
  }
  // Closed-loop yaw needs the IMU yaw rate. Request it only when enabled so
  // the open-loop (VESC-direct, no IMU hardware component) setup keeps
  // working unchanged.
  if (closed_loop_yaw_) {
    config.names.push_back("imu/angular_velocity.z");
    // Receipt time of that sample (CLOCK_MONOTONIC s), so update() can refuse
    // to close the loop on a sample that is not fresh -- see imu_timeout.
    config.names.push_back("imu/stamp");
  }
  return config;
}

controller_interface::CallbackReturn OmniDriveController::on_init() {
  auto_declare<std::vector<std::string>>("wheel_joint_names", {});
  auto_declare<double>("wheel_radius", 0.0485);
  auto_declare<double>("base_radius", 0.165);
  auto_declare<std::vector<double>>("wheel_angles_deg", {0.0, 120.0, 240.0});
  auto_declare<double>("cmd_vel_timeout", 0.5);
  auto_declare<bool>("use_stamped_vel", false);
  auto_declare<bool>("publish_odom", true);
  auto_declare<bool>("publish_tf", true);
  auto_declare<std::string>("odom_frame_id", std::string("odom"));
  auto_declare<std::string>("base_frame_id", std::string("base_link"));
  auto_declare<std::vector<double>>("twist_covariance_diagonal",
    std::vector<double>{0.001, 0.001, 0.0, 0.0, 0.0, 0.01});
  auto_declare<std::vector<double>>("pose_covariance_diagonal",
    std::vector<double>{0.001, 0.001, 0.0, 0.0, 0.0, 0.01});
  // Command acceleration limits; 0 = off. See max_linear_accel_ in the header.
  auto_declare<double>("max_linear_accel", 0.0);
  auto_declare<double>("max_angular_accel", 0.0);

  // Closed-loop yaw. Off by default so this is a no-op for the plain
  // VESC-direct setup. Translation stays open-loop; no feedforward term yet
  // (deferred -- see the header comment).
  auto_declare<bool>("closed_loop_yaw", false);
  auto_declare<double>("gyro_z_sign", 1.0);
  auto_declare<double>("yaw_filter_hz", 0.0);
  auto_declare<double>("i_clamp", 5.0);
  auto_declare<double>("yaw_deadband", 0.05);
  auto_declare<double>("i_leak_tau", 0.0);  // s; 0 = integral frozen inside the deadband
  auto_declare<double>("imu_timeout", 0.01);
  auto_declare<std::vector<double>>("pid_vx",   std::vector<double>{0.0, 0.0, 0.0});
  auto_declare<std::vector<double>>("pid_vy",   std::vector<double>{0.0, 0.0, 0.0});
  auto_declare<std::vector<double>>("pid_vyaw", std::vector<double>{0.0, 0.0, 0.0});
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn OmniDriveController::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  auto node = get_node();

  wheel_joint_names_ = node->get_parameter("wheel_joint_names").as_string_array();
  if (wheel_joint_names_.size() != 3) {
    RCLCPP_ERROR(node->get_logger(), "wheel_joint_names must have 3 elements, got %zu",
                 wheel_joint_names_.size());
    return controller_interface::CallbackReturn::ERROR;
  }

  wheel_radius_     = node->get_parameter("wheel_radius").as_double();
  base_radius_      = node->get_parameter("base_radius").as_double();
  cmd_vel_timeout_  = node->get_parameter("cmd_vel_timeout").as_double();
  use_stamped_vel_  = node->get_parameter("use_stamped_vel").as_bool();
  publish_odom_     = node->get_parameter("publish_odom").as_bool();
  publish_tf_       = node->get_parameter("publish_tf").as_bool();
  odom_frame_id_    = node->get_parameter("odom_frame_id").as_string();
  base_frame_id_    = node->get_parameter("base_frame_id").as_string();
  max_linear_accel_  = node->get_parameter("max_linear_accel").as_double();
  max_angular_accel_ = node->get_parameter("max_angular_accel").as_double();

  auto angles_deg = node->get_parameter("wheel_angles_deg").as_double_array();
  auto twist_cov  = node->get_parameter("twist_covariance_diagonal").as_double_array();
  auto pose_cov   = node->get_parameter("pose_covariance_diagonal").as_double_array();

  if (angles_deg.size() >= 3) {
    for (int i = 0; i < 3; ++i) wheel_angles_deg_[i] = angles_deg[i];
  }
  if (twist_cov.size() >= 6) {
    for (int i = 0; i < 6; ++i) twist_covariance_diagonal_[i] = twist_cov[i];
  }
  if (pose_cov.size() >= 6) {
    for (int i = 0; i < 6; ++i) pose_covariance_diagonal_[i] = pose_cov[i];
  }

  // Build geometry
  geometry_.wheel_radius = wheel_radius_;
  geometry_.base_radius  = base_radius_;
  for (int i = 0; i < 3; ++i) {
    geometry_.wheel_angles_rad[i] = wheel_angles_deg_[i] * M_PI / 180.0;
  }
  geometry_.invert.fill(false);

  // Closed-loop yaw setup. No-op when closed_loop_yaw is false: gains still
  // load, but state_interface_configuration() won't claim the IMU and
  // update() won't apply the correction.
  closed_loop_yaw_ = node->get_parameter("closed_loop_yaw").as_bool();
  {
    std::lock_guard<std::mutex> lock(tunable_mutex_);
    gyro_z_sign_    = node->get_parameter("gyro_z_sign").as_double();
    yaw_measurement_filter_.set_cutoff(node->get_parameter("yaw_filter_hz").as_double());
    i_clamp_        = node->get_parameter("i_clamp").as_double();
    yaw_deadband_   = node->get_parameter("yaw_deadband").as_double();
    i_leak_tau_     = node->get_parameter("i_leak_tau").as_double();
    imu_timeout_    = node->get_parameter("imu_timeout").as_double();
    pid_vx_gains_   = node->get_parameter("pid_vx").as_double_array();
    pid_vy_gains_   = node->get_parameter("pid_vy").as_double_array();
    pid_vyaw_gains_ = node->get_parameter("pid_vyaw").as_double_array();
    apply_pid_gains();
  }

  // Live-settable from here on: ros2 param set /omni_drive_controller <name>
  // ... takes effect on the very next update() cycle, no reload needed. See
  // the closed_loop_yaw_ comment in the header for why that one param is
  // excluded.
  on_set_params_handle_ = node->add_on_set_parameters_callback(
    std::bind(&OmniDriveController::on_set_parameters, this, std::placeholders::_1));

  // Odometry parameters
  Odometry::Params odom_params;
  odom_params.sigma_vx = twist_covariance_diagonal_[0];
  odom_params.sigma_vy = twist_covariance_diagonal_[1];
  odom_params.sigma_wz = twist_covariance_diagonal_[5];
  odometry_.setParams(odom_params);

  // Pre-fill odom message fields that don't change
  odom_msg_.header.frame_id    = odom_frame_id_;
  odom_msg_.child_frame_id     = base_frame_id_;

  // Build publishers
  if (publish_odom_) {
    auto pub = node->create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10));
    rt_odom_pub_ =
      std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(pub);
  }
  if (publish_tf_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node);
  }

  {
    auto debug_pub =
      node->create_publisher<geometry_msgs::msg::TwistStamped>("~/controlled_cmd", rclcpp::QoS(10));
    rt_debug_controlled_pub_ = std::make_shared<
      realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistStamped>>(debug_pub);
  }

  // Subscriber
  if (use_stamped_vel_) {
    sub_twist_stamped_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        TwistCmd cmd;
        cmd.linear_x  = msg->twist.linear.x;
        cmd.linear_y  = msg->twist.linear.y;
        cmd.angular_z = msg->twist.angular.z;
        cmd.stamp     = msg->header.stamp;
        rt_cmd_vel_.writeFromNonRT(cmd);
      });
  } else {
    sub_twist_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(10),
      [this, node](const geometry_msgs::msg::Twist::SharedPtr msg) {
        TwistCmd cmd;
        cmd.linear_x  = msg->linear.x;
        cmd.linear_y  = msg->linear.y;
        cmd.angular_z = msg->angular.z;
        cmd.stamp     = node->now();
        rt_cmd_vel_.writeFromNonRT(cmd);
      });
  }

  RCLCPP_INFO(node->get_logger(),
              "OmniDriveController configured: wheels=[%s,%s,%s] r=%.4f L=%.4f",
              wheel_joint_names_[0].c_str(), wheel_joint_names_[1].c_str(),
              wheel_joint_names_[2].c_str(), wheel_radius_, base_radius_);

  return controller_interface::CallbackReturn::SUCCESS;
}

void OmniDriveController::apply_pid_gains() {
  auto to_gains = [this](const std::vector<double>& v) {
    PidGains g;
    if (v.size() >= 3) { g.kp = v[0]; g.ki = v[1]; g.kd = v[2]; }
    g.i_clamp = i_clamp_;
    g.deadband = yaw_deadband_;
    g.i_leak_tau = i_leak_tau_;
    return g;
  };
  velocity_controller_.set_gains(to_gains(pid_vx_gains_), to_gains(pid_vy_gains_),
                                 to_gains(pid_vyaw_gains_));
}

rcl_interfaces::msg::SetParametersResult OmniDriveController::on_set_parameters(
  const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  // closed_loop_yaw decides, once at configure time, whether the IMU state
  // interface gets claimed at all (see state_interface_configuration()). A
  // live flip here can't retroactively claim an interface that was never
  // requested -- reject rather than silently no-op. Use the reload sequence
  // (inactive -> unconfigured -> inactive -> active) to actually change it.
  for (const auto& p : parameters) {
    if (p.get_name() == "closed_loop_yaw") {
      result.successful = false;
      result.reason = "closed_loop_yaw is configure-time only (it decides whether the IMU "
                      "state interface is claimed); use the reload sequence, not a live set";
      return result;
    }
  }

  std::lock_guard<std::mutex> lock(tunable_mutex_);
  for (const auto& p : parameters) {
    const auto& name = p.get_name();
    if (name == "max_linear_accel") { max_linear_accel_ = p.as_double(); continue; }
    if (name == "max_angular_accel") { max_angular_accel_ = p.as_double(); continue; }
    if (name == "gyro_z_sign") gyro_z_sign_ = p.as_double();
    else if (name == "yaw_filter_hz") yaw_measurement_filter_.set_cutoff(p.as_double());
    else if (name == "i_clamp") i_clamp_ = p.as_double();
    else if (name == "yaw_deadband") yaw_deadband_ = p.as_double();
    else if (name == "i_leak_tau") i_leak_tau_ = p.as_double();
    else if (name == "imu_timeout") imu_timeout_ = p.as_double();
    else if (name == "pid_vx") pid_vx_gains_ = p.as_double_array();
    else if (name == "pid_vy") pid_vy_gains_ = p.as_double_array();
    else if (name == "pid_vyaw") pid_vyaw_gains_ = p.as_double_array();
    else continue;
    apply_pid_gains();
  }
  return result;
}

controller_interface::CallbackReturn OmniDriveController::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  odometry_.reset();
  ramped_cmd_ = Twist2D{};
  TwistCmd zero{};
  zero.stamp = get_node()->now();
  rt_cmd_vel_.writeFromNonRT(zero);

  velocity_controller_.reset();
  yaw_measurement_filter_.reset();
  // Find the IMU interfaces by name rather than by position, so adding one can
  // never silently shift which value is read as the gyro.
  imu_gyro_idx_ = imu_stamp_idx_ = -1;
  for (size_t k = 0; k < state_interfaces_.size(); ++k) {
    const std::string n = state_interfaces_[k].get_name();
    if (n == "imu/angular_velocity.z") imu_gyro_idx_ = static_cast<int>(k);
    else if (n == "imu/stamp") imu_stamp_idx_ = static_cast<int>(k);
  }
  imu_gyro_z_bound_ = closed_loop_yaw_ && imu_gyro_idx_ >= 0 && imu_stamp_idx_ >= 0;
  imu_fresh_ = true;  // so the first stale tick is reported, including "no sample yet"
  if (closed_loop_yaw_ && !imu_gyro_z_bound_) {
    RCLCPP_WARN(get_node()->get_logger(),
                "closed_loop_yaw is on but imu/angular_velocity.z or imu/stamp is not "
                "available; falling back to open-loop yaw");
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn OmniDriveController::on_deactivate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(0.0);
  }
  velocity_controller_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type OmniDriveController::update(
  const rclcpp::Time& time, const rclcpp::Duration& period) {
  drive_heartbeat.store(std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count());

  // 1. Get command velocity
  const TwistCmd* cmd = rt_cmd_vel_.readFromRT();
  Twist2D body_cmd{};
  if (cmd) {
    double age = (time - cmd->stamp).seconds();
    if (cmd->stamp.nanoseconds() > 0 && age <= cmd_vel_timeout_) {
      body_cmd.vx = cmd->linear_x;
      body_cmd.vy = cmd->linear_y;
      body_cmd.wz = cmd->angular_z;
    }
  }

  const double dt_cmd = period.seconds();

  // Integrators are released whenever the command is all zero: the operator
  // let go of the deadman (teleop_twist_joy sends one zero twist, then goes
  // silent until the timeout above), or is holding it with the sticks
  // centred. An integral carried across that point is a correction for a
  // manoeuvre that is over -- after a rotation it left rc99 creeping at
  // standstill (rosbag2_2026_09_29-17_24_21). Only the integral: the
  // derivative keeps its previous error, and P still holds zero rate.
  const bool cmd_zero = body_cmd.vx == 0.0 && body_cmd.vy == 0.0 && body_cmd.wz == 0.0;

  // 1a. Acceleration limit. Everything downstream -- the yaw PID's setpoint
  //     and feedforward, the wheel commands -- sees the ramped command. A
  //     timed-out or zero command ramps down at the same rate.
  body_cmd = limit_acceleration(ramped_cmd_, body_cmd, max_linear_accel_.load(),
                                max_angular_accel_.load(), dt_cmd);
  ramped_cmd_ = body_cmd;

  // 1b. Closed-loop yaw. Feedback is the IMU gyro-z; translation stays
  //     open-loop (vx/vy gains default 0, so those axes pass through).
  //     measured.vx/vy are set equal to the command so the zero-gain
  //     translation axes carry no spurious error term. No feedforward term
  //     here yet (deferred -- see the header comment).
  Twist2D controlled = body_cmd;
  double debug_raw_gyro_z = 0.0, debug_filtered_gyro_z = 0.0, debug_imu_age = -1.0;
  if (closed_loop_yaw_ && imu_gyro_z_bound_) {
    // Brief lock: a live `ros2 param set` (on_set_parameters) can update
    // gyro_z_sign_/velocity_controller_/yaw_measurement_filter_ concurrently
    // from a non-RT executor thread. Held only for this block, not the whole
    // update() cycle.
    std::lock_guard<std::mutex> lock(tunable_mutex_);
    if (cmd_zero) velocity_controller_.reset_integrals();

    // Staleness. imu/stamp is the bridge's receipt time on CLOCK_MONOTONIC,
    // the same clock steady_clock reads here (same host), so the difference
    // is the sample's real age. A healthy 500 Hz stream is never more than a
    // few ms old; if the bridge dies or the Crazyflie is unplugged, the last
    // value (or 0) would otherwise sit in the interface forever and the loop
    // would keep correcting against it. Stale -> feedforward only.
    const double stamp = state_interfaces_[imu_stamp_idx_].get_value();
    const double now_mono = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const double age = now_mono - stamp;
    const bool fresh = stamp > 0.0 && age > -0.001 && age <= imu_timeout_;
    debug_imu_age = stamp > 0.0 ? age : -1.0;

    if (fresh != imu_fresh_) {
      // Logged only on transitions, so the RT thread is not spammed.
      if (!fresh) {
        // Drop PID history: an integral built before the gap is not a safe
        // starting point after it.
        velocity_controller_.reset();
        yaw_measurement_filter_.reset();
        if (stamp > 0.0) {
          RCLCPP_WARN(get_node()->get_logger(),
                      "IMU sample is %.1f ms old (limit %.1f ms): closed-loop yaw "
                      "suspended, running feedforward only", age * 1e3, imu_timeout_ * 1e3);
        } else {
          RCLCPP_WARN(get_node()->get_logger(),
                      "no IMU sample received yet: closed-loop yaw suspended, running "
                      "feedforward only");
        }
      } else {
        RCLCPP_INFO(get_node()->get_logger(),
                    "IMU fresh again (%.1f ms old): closed-loop yaw resumed", age * 1e3);
      }
      imu_fresh_ = fresh;
    }

    if (fresh) {
      const double raw_gyro_z = gyro_z_sign_ * state_interfaces_[imu_gyro_idx_].get_value();
      const double gyro_z = yaw_measurement_filter_.step(raw_gyro_z, dt_cmd);
      Twist2D measured{body_cmd.vx, body_cmd.vy, gyro_z};
      controlled = velocity_controller_.step(body_cmd, measured, dt_cmd);
      debug_raw_gyro_z = raw_gyro_z;
      debug_filtered_gyro_z = gyro_z;
    }
  }

  // Debug publish: fields repurposed to carry three signals at full update
  // rate in one message -- linear.x = raw gyro-z, linear.y = filtered gyro-z
  // (both 0 unless closed_loop_yaw is on, bound and fresh), angular.z =
  // controlled.wz (the PID's output), angular.y = IMU sample age in s (-1 when
  // no sample / not bound). Compare against /joint_states (post-mixer, "wheel
  // outputs") to see which stage any chatter enters at.
  if (rt_debug_controlled_pub_ && rt_debug_controlled_pub_->trylock()) {
    auto& msg = rt_debug_controlled_pub_->msg_;
    msg.header.stamp = time;
    msg.twist.linear.x = debug_raw_gyro_z;
    msg.twist.linear.y = debug_filtered_gyro_z;
    msg.twist.angular.y = debug_imu_age;
    msg.twist.linear.z = controlled.vx;
    msg.twist.angular.x = controlled.vy;
    msg.twist.angular.z = controlled.wz;
    rt_debug_controlled_pub_->unlockAndPublish();
  }

  // 2. Compute wheel commands and write. No slip feedforward / wheel-speed
  //    budget on this branch yet -- see the header comment.
  auto wheel_cmds = inverse_kinematics(geometry_, controlled);
  for (size_t i = 0; i < 3 && i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(wheel_cmds[i]);
  }

  // 3. Read wheel states for odometry
  std::array<double, 3> wheel_vels{};
  for (size_t i = 0; i < 3 && i < state_interfaces_.size(); ++i) {
    wheel_vels[i] = state_interfaces_[i].get_value();
  }
  Twist2D measured = forward_kinematics(geometry_, wheel_vels);

  // 4. Integrate odometry
  double dt = period.seconds();
  odometry_.update(measured, dt);

  // 5. Publish odom
  if (publish_odom_ && rt_odom_pub_ && rt_odom_pub_->trylock()) {
    auto& msg = rt_odom_pub_->msg_;
    msg.header.stamp = time;

    // Pose
    msg.pose.pose.position.x = odometry_.x();
    msg.pose.pose.position.y = odometry_.y();
    msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, odometry_.theta());
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();

    auto pose_cov = odometry_.poseCovariance();
    for (size_t i = 0; i < 36; ++i) msg.pose.covariance[i] = pose_cov[i];

    // Twist
    msg.twist.twist.linear.x  = measured.vx;
    msg.twist.twist.linear.y  = measured.vy;
    msg.twist.twist.angular.z = measured.wz;

    auto twist_cov = odometry_.twistCovariance();
    for (size_t i = 0; i < 36; ++i) msg.twist.covariance[i] = twist_cov[i];

    rt_odom_pub_->unlockAndPublish();
  }

  // 6. Publish TF
  if (publish_tf_ && tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp    = time;
    tf_msg.header.frame_id = odom_frame_id_;
    tf_msg.child_frame_id  = base_frame_id_;

    tf_msg.transform.translation.x = odometry_.x();
    tf_msg.transform.translation.y = odometry_.y();
    tf_msg.transform.translation.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, odometry_.theta());
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(tf_msg);
  }

  return controller_interface::return_type::OK;
}

}  // namespace robochief_ros2_control

PLUGINLIB_EXPORT_CLASS(robochief_ros2_control::OmniDriveController,
                       controller_interface::ControllerInterface)
