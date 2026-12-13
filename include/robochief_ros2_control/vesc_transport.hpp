// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "robochief_ros2_control/vesc_link.hpp"
#include "robochief_ros2_control/vesc_packet.hpp"

namespace robochief_ros2_control {

/// Talks to the three VESCs directly on a SocketCAN interface: SET_RPM is
/// one CAN frame per wheel, and telemetry is a GET_VALUES_SELECTIVE
/// round-robin run by an RX thread, one request in flight at a time.
class VescTransport : public VescLink {
public:
  struct Config {
    std::string interface = "can0";
    std::array<uint8_t, 3> can_ids{1, 2, 3};
    std::chrono::milliseconds command_timeout{200};
  };

  VescTransport();
  ~VescTransport() override;

  bool open(const Config& cfg);
  void close() override;
  bool is_open() const;

  /// Non-blocking. Sends SET_RPM to wheel vesc_index (0-2).
  void set_rpm(size_t vesc_index, int32_t erpm) override;

  /// Thread-safe snapshot of latest cached telemetry.
  vesc::Values latest(size_t vesc_index) const override;

  /// CLOCK_MONOTONIC timestamp (ns) of the last telemetry update for vesc_index.
  /// Lets a caller (odometry, slip estimation, ...) tell how stale a cached
  /// reading is instead of assuming it's as fresh as the control tick that read it.
  int64_t last_update_ns(size_t vesc_index) const override;

private:
  void rx_thread_fn();
  void send_frame(vesc::CanId cmd, uint8_t dest, const uint8_t* data, uint8_t len);
  void send_rpm(size_t vesc_index, int32_t erpm);
  void request_telemetry(size_t vesc_index);

  Config cfg_;
  int fd_{-1};
  std::atomic<bool> running_{false};
  std::thread rx_thread_;
  bool tx_error_logged_{false};

  mutable std::mutex tx_mutex_;
  mutable std::mutex values_mutex_;

  std::array<vesc::Values, 3> cached_values_{};
  std::array<std::atomic<int64_t>, 3> last_update_ns_{};

  // last_cmd_time_ uses a trick: store as nanoseconds since epoch in an atomic int64
  std::atomic<int64_t> last_cmd_ns_{0};
};

}  // namespace robochief_ros2_control
