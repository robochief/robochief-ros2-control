#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <string>

#include "hardware_interface/sensor_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "robochief_zeromq_bridge_cpp_lib/subscriber.hpp"

namespace robochief_ros2_control {

/// Sensor-only hardware interface for accel+gyro data polled off a Crazyflie/
/// Bolt board's own onboard IMU. cflib (the only CRTP/USB client available)
/// is Python-only, so scripts/crazyflie_imu_bridge.py owns the actual USB
/// link and republishes samples over a LOOPBACK-only ZMQ PUB socket -- this
/// never leaves the Jetson, unlike the mp1-passthrough IMU path, which
/// crosses the A7 bridge and a real network hop.
///
/// Wire format is 6 little-endian doubles [ax,ay,az,gx,gy,gz] (m/s^2, rad/s),
/// no protobuf: this is a private, single-consumer local channel, not a
/// schema shared across repos, so a fixed struct is the honest minimum
/// rather than dragging in machinery nothing else needs.
///
/// Exports the same "imu/<field>" state interface names
/// Mp1BridgeSystemHardware uses, so OmniDriveController's closed-loop-yaw
/// logic works unchanged regardless of which hardware component the IMU
/// state interface actually comes from.
class CrazyflieImuHardware : public hardware_interface::SensorInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(CrazyflieImuHardware)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo& info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  void on_sample(const std::string& raw);

  std::string bridge_host_{"127.0.0.1"};
  uint16_t zmq_port_{5560};

  void* zmq_context_{nullptr};
  std::unique_ptr<robochief_zeromq_bridge_cpp_lib::Subscriber> sub_;

  std::mutex sample_mtx_;
  std::array<double, 6> latest_sample_{0, 0, 0, 0, 0, 0};  // ax,ay,az,gx,gy,gz
  bool have_sample_{false};

  std::array<double, 3> imu_accel_{};
  std::array<double, 3> imu_gyro_{};

  rclcpp::Logger logger_{rclcpp::get_logger("CrazyflieImuHardware")};
};

}  // namespace robochief_ros2_control
