#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "robochief_ros2_control/vesc_packet.hpp"

namespace robochief_ros2_control {

class VescTransport {
public:
  struct Config {
    std::string device = "/dev/vesc0";
    uint32_t baud = 115200;
    std::array<uint8_t, 3> can_ids{1, 2, 3};
    std::chrono::milliseconds telemetry_period{10};
    std::chrono::milliseconds command_timeout{200};
  };

  VescTransport();
  ~VescTransport();

  bool open(const Config& cfg);
  void close();
  bool is_open() const;

  /// Non-blocking. Sends SET_RPM to vesc_index (0=master, 1-2=CAN slaves).
  void set_rpm(size_t vesc_index, int32_t erpm);

  /// Thread-safe snapshot of latest cached telemetry.
  vesc::Values latest(size_t vesc_index) const;

  /// Monotonic frame counter per VESC (detects stalled telemetry).
  uint64_t rx_count(size_t vesc_index) const;

private:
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

  // last_cmd_time_ uses a trick: store as nanoseconds since epoch in an atomic int64
  std::atomic<int64_t> last_cmd_ns_{0};
};

}  // namespace robochief_ros2_control
