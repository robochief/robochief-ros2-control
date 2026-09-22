#pragma once

#include <memory>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_publisher.h"
#include "sensor_msgs/msg/battery_state.hpp"

namespace robochief_ros2_control {

// Reads the "battery/voltage" and "battery/current" state interfaces exported
// by VescSystemHardware and republishes them as sensor_msgs/BatteryState.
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

  std::shared_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::BatteryState>> rt_pub_;
};

}  // namespace robochief_ros2_control
