#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "robochief_ros2_control/vesc_transport.hpp"

namespace robochief_ros2_control {

class VescSystemHardware : public hardware_interface::SystemInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(VescSystemHardware)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo& info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State& previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

  hardware_interface::return_type write(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  std::unique_ptr<VescTransport> transport_;

  std::string serial_device_;
  uint32_t baud_{115200};
  std::array<uint8_t, 3> can_ids_{1, 2, 3};
  int pole_pairs_{7};
  double gear_ratio_{1.0};
  bool use_tachometer_position_{true};
  std::array<bool, 3> invert_{false, false, false};
  int command_timeout_ms_{200};

  std::array<double, 3> hw_positions_{};
  std::array<double, 3> hw_velocities_{};
  std::array<double, 3> hw_commands_{};

  double erpm_to_rads(float erpm) const;
  int32_t rads_to_erpm(double rads) const;
};

}  // namespace robochief_ros2_control
