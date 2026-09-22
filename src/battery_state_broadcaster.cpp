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
  return config;
}

controller_interface::CallbackReturn BatteryStateBroadcaster::on_init() {
  auto_declare<std::string>("interface_name", interface_name_);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn BatteryStateBroadcaster::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  interface_name_ = get_node()->get_parameter("interface_name").as_string();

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
  return controller_interface::return_type::OK;
}

}  // namespace robochief_ros2_control

PLUGINLIB_EXPORT_CLASS(robochief_ros2_control::BatteryStateBroadcaster,
                       controller_interface::ControllerInterface)
