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
#include "robochief_ros2_control/vesc_serial_packet.hpp"

namespace robochief_ros2_control {

/// The pre-SocketCAN USB path, restored unchanged for A/B tests against the
/// CAN transport: SET_RPM to VESC 1 over USB, to 2/3 via FORWARD_CAN, and a
/// full GET_VALUES round-robin (one request in flight).
class VescSerialTransport : public VescLink {
public:
  struct Config {
    std::string device = "/dev/vesc0";
    uint32_t baud = 115200;
    std::array<uint8_t, 3> can_ids{1, 2, 3};
    std::chrono::milliseconds command_timeout{200};
  };

  VescSerialTransport();
  ~VescSerialTransport() override;

  bool open(const Config& cfg);
  void close() override;
  bool is_open() const;

  /// Non-blocking. Sends SET_RPM to vesc_index (0=master, 1-2=CAN slaves).
  void set_rpm(size_t vesc_index, int32_t erpm) override;

  /// Thread-safe snapshot of latest cached telemetry.
  vesc::Values latest(size_t vesc_index) const override;

  /// Monotonic frame counter per VESC (detects stalled telemetry).
  uint64_t rx_count(size_t vesc_index) const;

  /// CLOCK_MONOTONIC timestamp (ns) of the last telemetry update for vesc_index.
  /// Lets a caller (odometry, slip estimation, ...) tell how stale a cached
  /// reading is instead of assuming it's as fresh as the control tick that read it.
  int64_t last_update_ns(size_t vesc_index) const override;

private:
  // One GET_VALUES request in flight, and which wheel it belongs to. Replies
  // carry no sender ID (the VESC firmware strips FORWARD_CAN before replying),
  // so attribution only works because requests are answered in the order they
  // were sent -- this assumes the master VESC relays CAN-forwarded replies to
  // UART strictly FIFO. True on the firmware this was checked against; if a
  // future firmware ever reorders forwarded replies, attribution silently
  // corrupts (wheel N's voltage/velocity gets attributed to wheel M).
  struct PendingRequest {
    size_t wheel;
    int64_t sent_ns;
  };

  void rx_thread_fn();
  void send_bytes(const std::vector<uint8_t>& bytes);
  void request_telemetry(size_t vesc_index);
  void send_zero_all();

  Config cfg_;
  int fd_{-1};
  std::atomic<bool> running_{false};
  std::thread rx_thread_;

  mutable std::mutex tx_mutex_;
  mutable std::mutex values_mutex_;

  std::array<vesc::Values, 3> cached_values_{};
  std::array<std::atomic<uint64_t>, 3> rx_counts_{};
  std::array<std::atomic<int64_t>, 3> last_update_ns_{};

  // last_cmd_time_ uses a trick: store as nanoseconds since epoch in an atomic int64
  std::atomic<int64_t> last_cmd_ns_{0};
};

}  // namespace robochief_ros2_control
