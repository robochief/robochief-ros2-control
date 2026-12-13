// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "robochief_ros2_control/vesc_packet.hpp"

namespace robochief_ros2_control::vesc {

// USB-serial (COMM packet) framing, used only by VescSerialTransport. The CAN
// transport's packets are in vesc_packet.hpp.

enum class CommId : uint8_t {
  GET_VALUES  = 4,
  SET_CURRENT = 6,
  SET_RPM     = 8,
  FORWARD_CAN = 34,
};


/// Wrap payload in VESC wire frame.
/// len <= 255: [0x02][len_u8][payload][crc_hi][crc_lo][0x03]
/// len >  255: [0x03][len_hi][len_lo][payload][crc_hi][crc_lo][0x03]
std::vector<uint8_t> frame(const std::vector<uint8_t>& payload);

/// Extract complete payloads from a rolling byte buffer.
/// Partial frames are left in buffer. Frames with bad CRC are discarded.
std::vector<std::vector<uint8_t>> defragment(std::vector<uint8_t>& buffer);

/// Wrap an inner payload for a CAN-forwarded slave VESC.
/// Result: [FORWARD_CAN(34)][can_id][inner...]
std::vector<uint8_t> wrap_forward_can(uint8_t can_id, const std::vector<uint8_t>& inner);

/// Build SET_RPM payload: [SET_RPM(8)][erpm as big-endian int32]
std::vector<uint8_t> make_set_rpm(int32_t erpm);

/// Build GET_VALUES payload: [GET_VALUES(4)]
std::vector<uint8_t> make_get_values();

/// Parse a COMM_GET_VALUES reply payload (first byte must be comm_id=4).
/// Returns false on length mismatch or wrong comm_id.
/// Fills only the Values fields (current, erpm, v_in, tachometer, controller_id).
bool parse_get_values(const std::vector<uint8_t>& payload, Values& out);

}  // namespace robochief_ros2_control::vesc
