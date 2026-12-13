// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include "robochief_ros2_control/vesc_system_hardware.hpp"

#include "robochief_ros2_control/vesc_serial_transport.hpp"
#include "robochief_ros2_control/vesc_transport.hpp"

#include <sys/mman.h>

#include <chrono>
#include <cmath>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace robochief_ros2_control {

static const double kTwoPi = 2.0 * M_PI;

hardware_interface::CallbackReturn VescSystemHardware::on_init(
  const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info.joints.size() != 3) {
    RCLCPP_ERROR(rclcpp::get_logger("VescSystemHardware"),
                 "Expected 3 joints, got %zu", info.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  auto get_param = [&](const std::string& key, const std::string& def) {
    auto it = info.hardware_parameters.find(key);
    return it != info.hardware_parameters.end() ? it->second : def;
  };

  transport_type_ = get_param("transport", "can");
  if (transport_type_ != "can" && transport_type_ != "serial") {
    RCLCPP_ERROR(rclcpp::get_logger("VescSystemHardware"),
                 "transport must be \"can\" or \"serial\", got \"%s\"", transport_type_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  can_interface_ = get_param("can_interface", "can0");
  serial_device_ = get_param("serial_device", "/dev/vesc0");
  can_ids_[0] = static_cast<uint8_t>(std::stoul(get_param("can_id_w1", "1")));
  can_ids_[1] = static_cast<uint8_t>(std::stoul(get_param("can_id_w2", "2")));
  can_ids_[2] = static_cast<uint8_t>(std::stoul(get_param("can_id_w3", "3")));
  pole_pairs_ = std::stoi(get_param("pole_pairs", "2"));
  gear_ratio_ = std::stod(get_param("gear_ratio", "4.3"));
  use_tachometer_position_ = (get_param("use_tachometer_position", "true") == "true");
  invert_[0] = (get_param("invert_w1", "false") == "true");
  invert_[1] = (get_param("invert_w2", "false") == "true");
  invert_[2] = (get_param("invert_w3", "false") == "true");
  command_timeout_ms_ = std::stoi(get_param("command_timeout_ms", "200"));

  RCLCPP_INFO(rclcpp::get_logger("VescSystemHardware"),
              "Parameters: transport=%s device=%s can_ids=[%d,%d,%d] pole_pairs=%d "
              "gear_ratio=%.3f use_tach=%d timeout_ms=%d",
              transport_type_.c_str(), link_name().c_str(), can_ids_[0], can_ids_[1], can_ids_[2],
              pole_pairs_, gear_ratio_, use_tachometer_position_, command_timeout_ms_);

  hw_positions_.fill(0.0);
  hw_velocities_.fill(0.0);
  hw_commands_.fill(0.0);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn VescSystemHardware::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  const auto timeout = std::chrono::milliseconds(command_timeout_ms_);
  bool opened = false;
  if (transport_type_ == "serial") {
    auto t = std::make_unique<VescSerialTransport>();
    VescSerialTransport::Config cfg;
    cfg.device = serial_device_;
    cfg.can_ids = can_ids_;
    cfg.command_timeout = timeout;
    opened = t->open(cfg);
    transport_ = std::move(t);
  } else {
    auto t = std::make_unique<VescTransport>();
    VescTransport::Config cfg;
    cfg.interface = can_interface_;
    cfg.can_ids = can_ids_;
    cfg.command_timeout = timeout;
    opened = t->open(cfg);
    transport_ = std::move(t);
  }

  if (!opened) {
    RCLCPP_ERROR(rclcpp::get_logger("VescSystemHardware"),
                 "Failed to open VESC %s transport on %s", transport_type_.c_str(),
                 link_name().c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("VescSystemHardware"),
              "VESC %s transport opened on %s", transport_type_.c_str(),
              link_name().c_str());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn VescSystemHardware::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  hw_positions_.fill(0.0);
  hw_velocities_.fill(0.0);
  hw_commands_.fill(0.0);

  for (size_t i = 0; i < 3; ++i) {
    transport_->set_rpm(i, 0);
  }

  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    RCLCPP_WARN(rclcpp::get_logger("VescSystemHardware"),
                "mlockall failed (insufficient RLIMIT_MEMLOCK?): %s", strerror(errno));
  }

  RCLCPP_INFO(rclcpp::get_logger("VescSystemHardware"), "Hardware activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn VescSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  for (size_t i = 0; i < 3; ++i) {
    transport_->set_rpm(i, 0);
  }
  transport_->close();
  RCLCPP_INFO(rclcpp::get_logger("VescSystemHardware"), "Hardware deactivated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> VescSystemHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    interfaces.emplace_back(info_.joints[i].name,
                            hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    interfaces.emplace_back(info_.joints[i].name,
                            hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
  }
  interfaces.emplace_back("battery", "voltage", &hw_battery_voltage_);
  interfaces.emplace_back("battery", "current", &hw_battery_current_);
  for (size_t i = 0; i < 3; ++i) {
    interfaces.emplace_back("vesc", "telemetry_stamp_" + std::to_string(i + 1),
                            &hw_telem_stamp_[i]);
  }
  interfaces.emplace_back("vesc", "write_us", &hw_write_us_);
  for (size_t i = 0; i < 3; ++i) {
    interfaces.emplace_back("vesc", "current_motor_" + std::to_string(i + 1),
                            &hw_current_motor_[i]);
    interfaces.emplace_back("vesc", "current_in_" + std::to_string(i + 1), &hw_current_in_[i]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
VescSystemHardware::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    interfaces.emplace_back(info_.joints[i].name,
                            hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
  }
  return interfaces;
}

hardware_interface::return_type VescSystemHardware::read(
  const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  double battery_current = 0.0;
  for (size_t i = 0; i < 3; ++i) {
    vesc::Values v = transport_->latest(i);
    double vel = erpm_to_rads(v.erpm);
    if (invert_[i]) vel = -vel;
    hw_velocities_[i] = vel;

    if (use_tachometer_position_) {
      // tachometer is signed: counts 6 steps per eRev, increases/decreases with direction.
      // tachometer_abs is unsigned magnitude — wrong for position tracking.
      hw_positions_[i] = static_cast<double>(v.tachometer) * kTwoPi /
                         (6.0 * pole_pairs_ * gear_ratio_);
      if (invert_[i]) hw_positions_[i] = -hw_positions_[i];
    } else {
      hw_positions_[i] += vel * period.seconds();
    }

    if (i == 0) hw_battery_voltage_ = v.v_in;
    battery_current += v.current_in;
    hw_current_motor_[i] = v.current_motor;
    hw_current_in_[i] = v.current_in;
    hw_telem_stamp_[i] = static_cast<double>(transport_->last_update_ns(i)) * 1e-9;
  }
  hw_battery_current_ = battery_current;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type VescSystemHardware::write(
  const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  const auto t0 = std::chrono::steady_clock::now();
  for (size_t i = 0; i < 3; ++i) {
    double cmd = hw_commands_[i];
    if (invert_[i]) cmd = -cmd;
    transport_->set_rpm(i, rads_to_erpm(cmd));
  }
  hw_write_us_ = std::chrono::duration<double, std::micro>(
      std::chrono::steady_clock::now() - t0).count();
  return hardware_interface::return_type::OK;
}

double VescSystemHardware::erpm_to_rads(float erpm) const {
  return static_cast<double>(erpm) * kTwoPi / (pole_pairs_ * gear_ratio_ * 60.0);
}

int32_t VescSystemHardware::rads_to_erpm(double rads) const {
  return static_cast<int32_t>(rads * pole_pairs_ * gear_ratio_ * 60.0 / kTwoPi);
}

}  // namespace robochief_ros2_control

PLUGINLIB_EXPORT_CLASS(robochief_ros2_control::VescSystemHardware,
                       hardware_interface::SystemInterface)
