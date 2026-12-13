// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include "robochief_ros2_control/battery_state_broadcaster.hpp"

#include <limits>

#include "pluginlib/class_list_macros.hpp"

namespace robochief_ros2_control {

controller_interface::InterfaceConfiguration
BatteryStateBroadcaster::command_interface_configuration() const {
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration
BatteryStateBroadcaster::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = {interface_name_ + "/voltage", interface_name_ + "/current"};
  if (!wheel_interface_name_.empty()) {
    for (const char* kind : {"current_motor_", "current_in_"}) {
      for (int i = 1; i <= 3; ++i) {
        config.names.push_back(wheel_interface_name_ + "/" + kind + std::to_string(i));
      }
    }
  }
  return config;
}

controller_interface::CallbackReturn BatteryStateBroadcaster::on_init() {
  auto_declare<std::string>("interface_name", interface_name_);
  auto_declare<std::string>("wheel_interface_name", wheel_interface_name_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn BatteryStateBroadcaster::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  interface_name_ = get_node()->get_parameter("interface_name").as_string();
  wheel_interface_name_ = get_node()->get_parameter("wheel_interface_name").as_string();
  rt_wheel_pub_.reset();
  if (!wheel_interface_name_.empty()) {
    auto wpub = get_node()->create_publisher<std_msgs::msg::Float64MultiArray>(
      "~/wheel_currents", rclcpp::SensorDataQoS());
    rt_wheel_pub_ = std::make_shared<
      realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(wpub);
    auto& w = rt_wheel_pub_->msg_;
    w.layout.dim.resize(1);
    w.layout.dim[0].label = "current_motor_1,current_motor_2,current_motor_3,"
                            "current_in_1,current_in_2,current_in_3";
    w.layout.dim[0].size = 6;
    w.layout.dim[0].stride = 6;
    w.data.assign(6, 0.0);
  }

  auto pub = get_node()->create_publisher<sensor_msgs::msg::BatteryState>(
    "~/battery_state", rclcpp::SensorDataQoS());
  rt_pub_ =
    std::make_shared<realtime_tools::RealtimePublisher<sensor_msgs::msg::BatteryState>>(pub);

  auto& msg = rt_pub_->msg_;
  msg.present = true;
  msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
  msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
  msg.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LIPO;
  msg.percentage = std::numeric_limits<float>::quiet_NaN();
  msg.charge = std::numeric_limits<float>::quiet_NaN();
  msg.capacity = std::numeric_limits<float>::quiet_NaN();
  msg.design_capacity = std::numeric_limits<float>::quiet_NaN();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn BatteryStateBroadcaster::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn BatteryStateBroadcaster::on_deactivate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type BatteryStateBroadcaster::update(
  const rclcpp::Time& time, const rclcpp::Duration& /*period*/) {
  if (rt_pub_ && rt_pub_->trylock()) {
    rt_pub_->msg_.header.stamp = time;
    rt_pub_->msg_.voltage = static_cast<float>(state_interfaces_[0].get_value());
    rt_pub_->msg_.current = static_cast<float>(state_interfaces_[1].get_value());
    rt_pub_->unlockAndPublish();
  }
  // No header in Float64MultiArray: align by receive time (same 200 Hz tick).
  if (rt_wheel_pub_ && rt_wheel_pub_->trylock()) {
    for (size_t i = 0; i < 6; ++i) {
      rt_wheel_pub_->msg_.data[i] = state_interfaces_[2 + i].get_value();
    }
    rt_wheel_pub_->unlockAndPublish();
  }
  return controller_interface::return_type::OK;
}

}  // namespace robochief_ros2_control

PLUGINLIB_EXPORT_CLASS(robochief_ros2_control::BatteryStateBroadcaster,
                       controller_interface::ControllerInterface)
