#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "robochief_protobuf_definitions/messages.pb.h"
#include "robochief_zeromq_bridge_cpp_lib/publisher_proto.hpp"
#include "robochief_zeromq_bridge_cpp_lib/subscriber_proto.hpp"

namespace robochief_ros2_control {

/// ros2_control SystemInterface for the mp1-passthrough variant.
///
/// Instead of driving the VESCs directly over CAN (VescSystemHardware), this
/// sends per-wheel velocity setpoints to the STM32MP1 over ZMQ; the M4 firmware,
/// running in wheel-velocity passthrough mode, relays them to the VESCs over CAN.
/// Telemetry (IMU, bus voltage) comes back on the uplink.
///
/// Bridge naming (matches robochief-protobuf-definitions):
///   Downlink  = commands TO the robot   -> bridge controller_sub_port (5555)
///   Uplink    = telemetry FROM the robot -> bridge controller_pub_port (5556)
///
/// The omni kinematics and odometry are unchanged and live in the controller;
/// this class only moves bytes and exposes the standard velocity + IMU
/// interfaces.
class Mp1BridgeSystemHardware : public hardware_interface::SystemInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Mp1BridgeSystemHardware)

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
  void on_uplink(const messages::Uplink& uplink);

  // Humble's SystemInterface has no get_logger()/get_clock(); use our own.
  rclcpp::Logger logger_{rclcpp::get_logger("Mp1BridgeSystemHardware")};
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};

  // --- config ---
  std::string bridge_host_{"127.0.0.1"};   // where the MP1 bridge is reachable
  uint16_t downlink_port_{5555};           // we PUB commands here
  uint16_t uplink_port_{5556};             // we SUB telemetry here
  std::array<bool, 3> invert_{false, false, false};
  int command_timeout_ms_{200};

  // --- ZMQ transport (bridge lib) ---
  void* zmq_context_{nullptr};
  std::unique_ptr<robochief_zeromq_bridge_cpp_lib::PublisherProto<messages::Downlink>> pub_;
  std::unique_ptr<robochief_zeromq_bridge_cpp_lib::SubscriberProto<messages::Uplink>> sub_;

  // --- latest uplink, written by the subscriber thread, read in read() ---
  std::mutex uplink_mtx_;
  messages::Uplink latest_uplink_;
  bool have_uplink_{false};

  // --- ros2_control interface storage ---
  std::array<double, 3> hw_commands_{};    // wheel velocity setpoints [rad/s]
  std::array<double, 3> hw_velocities_{};  // wheel velocity state [rad/s]
  std::array<double, 3> hw_positions_{};   // integrated wheel position [rad]

  // IMU (standard imu_sensor interface names)
  std::array<double, 3> imu_accel_{};              // linear_acceleration x/y/z
  std::array<double, 3> imu_gyro_{};               // angular_velocity x/y/z
  std::array<double, 4> imu_orientation_{0, 0, 0, 1};  // orientation x/y/z/w

  double battery_voltage_{0.0};

  // watchdog: stop commanding if the controller has gone quiet
  rclcpp::Time last_write_{0, 0, RCL_ROS_TIME};
};

}  // namespace robochief_ros2_control
