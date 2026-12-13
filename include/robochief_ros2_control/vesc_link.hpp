// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>

#include "robochief_ros2_control/vesc_packet.hpp"

namespace robochief_ros2_control {

/// What VescSystemHardware needs from a VESC transport. Two implementations:
/// VescTransport (SocketCAN, the default) and VescSerialTransport (USB to
/// VESC 1 + FORWARD_CAN, kept for A/B tests). Selected by the hardware
/// parameter `transport`.
class VescLink {
public:
  virtual ~VescLink() = default;
  /// Non-blocking. Sends SET_RPM to wheel vesc_index (0-2).
  virtual void set_rpm(size_t vesc_index, int32_t erpm) = 0;
  /// Thread-safe snapshot of the latest cached telemetry.
  virtual vesc::Values latest(size_t vesc_index) const = 0;
  /// CLOCK_MONOTONIC ns of the last telemetry update for vesc_index.
  virtual int64_t last_update_ns(size_t vesc_index) const = 0;
  virtual void close() = 0;
};

}  // namespace robochief_ros2_control
