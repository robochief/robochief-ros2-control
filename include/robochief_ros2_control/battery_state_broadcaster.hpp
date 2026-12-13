// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_publisher.h"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace robochief_ros2_control {

// Reads the "battery/voltage" and "battery/current" state interfaces exported
// by VescSystemHardware and republishes them as sensor_msgs/BatteryState.
// With wheel_interface_name set (default "vesc"), it also publishes
// ~/wheel_currents (Float64MultiArray, A): [motor_1, motor_2, motor_3,
// in_1, in_2, in_3] from <wheel_interface_name>/current_{motor,in}_N.
// Empty string = off (hardware without those interfaces).
class BatteryStateBroadcaster : public controller_interface::ControllerInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(BatteryStateBroadcaster)

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_init() override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  std::string interface_name_ = "battery";
  std::string wheel_interface_name_ = "vesc";

  std::shared_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::BatteryState>> rt_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>> rt_wheel_pub_;
};

}  // namespace robochief_ros2_control
