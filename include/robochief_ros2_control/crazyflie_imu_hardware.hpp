// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/sensor_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

struct libusb_context;
struct libusb_device_handle;

namespace robochief_ros2_control {

/// Sensor-only hardware interface for the accel+gyro of a Crazyflie/Bolt,
/// read directly over USB with libusb in its own thread -- no Python, no
/// cflib, no separate bridge process, no ZMQ. The thread speaks CRTP (see
/// crtp.hpp): it resets any log blocks left from a previous session, looks up
/// acc.x/y/z and gyro.x/y/z in the log TOC by name, creates one block holding
/// all six and starts it at log_period_ms. It reconnects on its own if the
/// board is unplugged or goes quiet.
///
/// The Crazyflie firmware hands out gyro already filtered and calibrated, in
/// deg/s, and acceleration in G; both are converted to SI here.
///
/// "imu/stamp" is the receipt time of the sample in CLOCK_MONOTONIC seconds,
/// the clock VescTransport stamps wheel telemetry with and OmniDriveController
/// judges staleness against. It marks when the USB read completed, so it
/// excludes the Crazyflie's internal and USB-transfer time before that.
///
/// Parameters (hardware <param> in the xacro):
///   log_period_ms       log block period, default 2 (500 Hz). 1 ms is the
///                       protocol's floor; the firmware updates gyro at 1 kHz.
///   rx_thread_priority  SCHED_FIFO priority of the reader, default 55; 0 leaves
///                       it on the normal scheduler. Needs an rtprio limit.
class CrazyflieImuHardware : public hardware_interface::SensorInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(CrazyflieImuHardware)

  ~CrazyflieImuHardware() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo& info) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State& previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  void rx_thread_fn();
  void stop_thread();
  libusb_device_handle* open_crazyflie();
  bool start_logging(libusb_device_handle* h);
  void close_crazyflie(libusb_device_handle* h);
  bool send(libusb_device_handle* h, const std::vector<uint8_t>& pkt);
  int recv(libusb_device_handle* h, uint8_t* buf, int timeout_ms);
  /// Send pkt and wait for a reply accepted by `match`, retrying on timeout.
  template <typename Match>
  bool request(libusb_device_handle* h, const std::vector<uint8_t>& pkt, Match match,
               int timeout_ms = 100, int attempts = 3);

  int log_period_ms_{2};
  int rx_thread_priority_{55};

  libusb_context* usb_ctx_{nullptr};
  std::thread rx_thread_;
  std::atomic<bool> running_{false};

  std::mutex sample_mtx_;
  std::array<double, 7> latest_sample_{};  // ax,ay,az,gx,gy,gz,stamp
  bool have_sample_{false};

  std::array<double, 3> imu_accel_{};
  std::array<double, 3> imu_gyro_{};
  double imu_stamp_{0.0};
  // Constant identity: the Crazyflie streams no attitude, but
  // imu_sensor_broadcaster requires orientation.* interfaces. Its
  // orientation covariance is set to -1 ("unknown", REP-145) in controllers.yaml.
  std::array<double, 4> imu_orientation_{0.0, 0.0, 0.0, 1.0};

  rclcpp::Logger logger_{rclcpp::get_logger("CrazyflieImuHardware")};
};

}  // namespace robochief_ros2_control
