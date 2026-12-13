// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "robochief_ros2_control/vesc_link.hpp"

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
  std::unique_ptr<VescLink> transport_;

  // "can" (SocketCAN, default) or "serial" (USB to VESC 1 + FORWARD_CAN).
  std::string transport_type_{"can"};
  std::string can_interface_;
  std::string serial_device_;
  std::array<uint8_t, 3> can_ids_{1, 2, 3};
  int pole_pairs_{2};
  double gear_ratio_{4.3};
  bool use_tachometer_position_{true};
  std::array<bool, 3> invert_{false, false, false};
  int command_timeout_ms_{200};

  std::array<double, 3> hw_positions_{};
  std::array<double, 3> hw_velocities_{};
  std::array<double, 3> hw_commands_{};
  // Shared battery bus: voltage from wheel_1's VESC (all three read the same
  // rail), current is the sum of the three VESCs' input currents, i.e. what
  // the pack (and its 20 A fuse) supplies; negative = regen into the pack.
  double hw_battery_voltage_{0.0};
  double hw_battery_current_{0.0};
  // Per wheel, exported under the "vesc" gpio as current_motor_N / current_in_N.
  // Motor current is the torque-producing one and reads far above the input
  // current at low duty (launches, low speed).
  std::array<double, 3> hw_current_motor_{};
  std::array<double, 3> hw_current_in_{};

  // Diagnostics, exported under the "vesc" gpio. telemetry_stamp is when the
  // RX thread received each wheel's latest reply, in CLOCK_MONOTONIC seconds --
  // the same clock and units as CrazyflieImuHardware's imu/stamp, so the two
  // are directly comparable. A wheel whose stamp stops advancing is dead, which
  // velocity alone cannot show: a stopped wheel reads 0 whether its telemetry
  // is fresh or stale. write_us is how long the previous write() took, mutex
  // wait included -- i.e. how much of the tick sending the commands cost.
  std::array<double, 3> hw_telem_stamp_{};
  double hw_write_us_{0.0};

  const std::string& link_name() const {
    return transport_type_ == "serial" ? serial_device_ : can_interface_;
  }
  double erpm_to_rads(float erpm) const;
  int32_t rads_to_erpm(double rads) const;
};

}  // namespace robochief_ros2_control
