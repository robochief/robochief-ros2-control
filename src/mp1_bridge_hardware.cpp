#include "robochief_ros2_control/mp1_bridge_hardware.hpp"

#include <cmath>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "zmq.h"

namespace robochief_ros2_control {

namespace {

std::string param_or(const hardware_interface::HardwareInfo& info,
                     const std::string& key, const std::string& def) {
  auto it = info.hardware_parameters.find(key);
  return it != info.hardware_parameters.end() ? it->second : def;
}
bool param_bool(const hardware_interface::HardwareInfo& info,
                const std::string& key, bool def) {
  auto it = info.hardware_parameters.find(key);
  if (it == info.hardware_parameters.end()) return def;
  return it->second == "true" || it->second == "1";
}
}  // namespace

hardware_interface::CallbackReturn Mp1BridgeSystemHardware::on_init(
  const hardware_interface::HardwareInfo& info) {
  if (SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.joints.size() != 3) {
    RCLCPP_FATAL(logger_, "mp1-passthrough expects exactly 3 wheel joints, got %zu",
                 info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  bridge_host_       = param_or(info_, "bridge_host", bridge_host_);
  downlink_port_     = static_cast<uint16_t>(std::stoi(param_or(info_, "downlink_port", "5555")));
  uplink_port_       = static_cast<uint16_t>(std::stoi(param_or(info_, "uplink_port", "5556")));
  command_timeout_ms_ = std::stoi(param_or(info_, "command_timeout_ms", "200"));
  invert_[0] = param_bool(info_, "invert_w1", false);
  invert_[1] = param_bool(info_, "invert_w2", false);
  invert_[2] = param_bool(info_, "invert_w3", false);

  RCLCPP_INFO(logger_,
              "mp1-passthrough: bridge %s downlink=%u uplink=%u",
              bridge_host_.c_str(), downlink_port_, uplink_port_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Mp1BridgeSystemHardware::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  zmq_context_ = zmq_ctx_new();
  if (!zmq_context_) {
    RCLCPP_FATAL(logger_, "failed to create ZMQ context");
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    pub_ = std::make_unique<
      robochief_zeromq_bridge_cpp_lib::PublisherProto<messages::Downlink>>(
      zmq_context_, bridge_host_, downlink_port_, "", false);
    sub_ = std::make_unique<
      robochief_zeromq_bridge_cpp_lib::SubscriberProto<messages::Uplink>>(
      zmq_context_, bridge_host_, uplink_port_,
      std::bind(&Mp1BridgeSystemHardware::on_uplink, this, std::placeholders::_1),
      "", false);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(logger_, "failed to open ZMQ transport: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

void Mp1BridgeSystemHardware::on_uplink(const messages::Uplink& uplink) {
  std::lock_guard<std::mutex> lk(uplink_mtx_);
  latest_uplink_ = uplink;
  have_uplink_ = true;
}

std::vector<hardware_interface::StateInterface>
Mp1BridgeSystemHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> s;
  for (size_t i = 0; i < 3; ++i) {
    s.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    s.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
  }
  // IMU sensor, standard imu_sensor interface names.
  s.emplace_back("imu", "linear_acceleration.x", &imu_accel_[0]);
  s.emplace_back("imu", "linear_acceleration.y", &imu_accel_[1]);
  s.emplace_back("imu", "linear_acceleration.z", &imu_accel_[2]);
  s.emplace_back("imu", "angular_velocity.x", &imu_gyro_[0]);
  s.emplace_back("imu", "angular_velocity.y", &imu_gyro_[1]);
  s.emplace_back("imu", "angular_velocity.z", &imu_gyro_[2]);
  s.emplace_back("imu", "orientation.x", &imu_orientation_[0]);
  s.emplace_back("imu", "orientation.y", &imu_orientation_[1]);
  s.emplace_back("imu", "orientation.z", &imu_orientation_[2]);
  s.emplace_back("imu", "orientation.w", &imu_orientation_[3]);
  s.emplace_back("battery", "voltage", &battery_voltage_);
  return s;
}

std::vector<hardware_interface::CommandInterface>
Mp1BridgeSystemHardware::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> c;
  for (size_t i = 0; i < 3; ++i) {
    c.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
  }
  return c;
}

hardware_interface::CallbackReturn Mp1BridgeSystemHardware::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  hw_commands_.fill(0.0);
  last_write_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Mp1BridgeSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  hw_commands_.fill(0.0);
  if (pub_) {
    messages::Downlink dl;
    dl.set_wheel_1_w_set(0.0f);
    dl.set_wheel_2_w_set(0.0f);
    dl.set_wheel_3_w_set(0.0f);
    dl.set_desired_drive_state(messages::STOP);
    pub_->publish(dl);
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type Mp1BridgeSystemHardware::read(
  const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  messages::Uplink u;
  bool got;
  {
    std::lock_guard<std::mutex> lk(uplink_mtx_);
    got = have_uplink_;
    if (got) u = latest_uplink_;
  }
  if (got) {
    if (u.has_imu()) {
      imu_accel_[0] = u.imu().acceleration().x();
      imu_accel_[1] = u.imu().acceleration().y();
      imu_accel_[2] = u.imu().acceleration().z();
      // Euler angular_velocity: roll/pitch/yaw == body x/y/z rates.
      imu_gyro_[0] = u.imu().angular_velocity().roll();
      imu_gyro_[1] = u.imu().angular_velocity().pitch();
      imu_gyro_[2] = u.imu().angular_velocity().yaw();
      imu_orientation_[0] = u.imu().orientation().x();
      imu_orientation_[1] = u.imu().orientation().y();
      imu_orientation_[2] = u.imu().orientation().z();
      imu_orientation_[3] = u.imu().orientation().w();
    }
    if (u.has_battery()) battery_voltage_ = u.battery().voltage();
  }

  // ponytail: per-wheel MEASURED velocity is not in the Uplink proto today
  // (joint_states carries a single aggregate joint, battery only voltage/temps).
  // Echo the commanded wheel velocity as the state so odometry runs open-loop.
  // The M4 runs a closed VESC RPM loop, so at steady state commanded ~= actual.
  // Upgrade path: add per-wheel measured erpm to the Uplink proto + firmware,
  // then read it here for true wheel-odometry feedback.
  for (size_t i = 0; i < 3; ++i) {
    hw_velocities_[i] = hw_commands_[i];
    hw_positions_[i] += hw_velocities_[i] * period.seconds();
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Mp1BridgeSystemHardware::write(
  const rclcpp::Time& time, const rclcpp::Duration& /*period*/) {
  if (!pub_) return hardware_interface::return_type::ERROR;

  messages::Downlink dl;
  for (size_t i = 0; i < 3; ++i) {
    double cmd = hw_commands_[i];
    if (invert_[i]) cmd = -cmd;
    const float c = static_cast<float>(cmd);
    if (i == 0) dl.set_wheel_1_w_set(c);
    else if (i == 1) dl.set_wheel_2_w_set(c);
    else dl.set_wheel_3_w_set(c);
  }
  // wheel_mode is RC-selected on the robot (PASS switch) and only REPORTED in the
  // uplink -- there is no Downlink field to request it. Ask for DRIVE so the M4
  // is armed; the operator must put the RC in PASS for these setpoints to reach
  // the VESCs. Warn (throttled) when the robot says it is ignoring us.
  dl.set_desired_drive_state(messages::DRIVE);
  pub_->publish(dl);
  last_write_ = time;

  {
    std::lock_guard<std::mutex> lk(uplink_mtx_);
    if (have_uplink_ && !latest_uplink_.wheel_mode()) {
      RCLCPP_WARN_THROTTLE(logger_, throttle_clock_, 2000,
                           "robot not in wheel-passthrough (PASS) mode -- wheel "
                           "setpoints are being ignored");
    }
  }
  return hardware_interface::return_type::OK;
}

}  // namespace robochief_ros2_control

PLUGINLIB_EXPORT_CLASS(robochief_ros2_control::Mp1BridgeSystemHardware,
                       hardware_interface::SystemInterface)
