// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace robochief_ros2_control::vesc {

// VESC CAN packet ids (the command half of the 29-bit extended id; the low
// byte is the destination controller id). See the VESC firmware's
// CAN_PACKET_ID enum.
enum class CanId : uint8_t {
  SET_RPM              = 3,
  FILL_RX_BUFFER       = 5,
  PROCESS_RX_BUFFER    = 7,
  PROCESS_SHORT_BUFFER = 8,
};

constexpr uint8_t kCommGetValuesSelective = 50;

// GET_VALUES_SELECTIVE field mask: only what VescSystemHardware reads.
// Bits follow COMM_GET_VALUES' field order: 2 avg motor current, 3 avg input
// current, 7 rpm, 8 v_in, 13 tachometer, 17 controller_id. The reply is 24
// bytes, i.e. 4 FILL_RX_BUFFER frames + 1 PROCESS_RX_BUFFER, against 12 frames
// for a full GET_VALUES. Without bit 3 (20 bytes, 3 + 1 frames) the test robot measured
// 333 Hz/wheel at 1.0 ms round trip, vs 142 Hz/wheel at 2.4 ms for the full
// reply (2026-09-29); re-measure the rate with bit 3 on.
constexpr uint32_t kTelemetryMask =
    (1u << 2) | (1u << 3) | (1u << 7) | (1u << 8) | (1u << 13) | (1u << 17);

struct Values {
  float   current_motor = 0.0f;  // A, averaged since the previous request
  // A drawn from the battery (negative = regen), averaged likewise. Roughly
  // current_motor x duty, so far smaller than it at low speed.
  float   current_in    = 0.0f;
  float   erpm          = 0.0f;  // electrical RPM
  float   v_in          = 0.0f;  // V
  int32_t tachometer    = 0;     // signed, 6 counts per electrical revolution
  int     controller_id = -1;    // id of the VESC that sent the reply
};

/// CRC-16/XMODEM: poly=0x1021, init=0x0000, no reflect, no final XOR.
uint16_t crc16(const uint8_t* data, size_t len);

/// Build the COMM payload [GET_VALUES_SELECTIVE][kTelemetryMask as BE u32].
std::vector<uint8_t> make_get_values_selective();

/// Parse a GET_VALUES_SELECTIVE reply requested with kTelemetryMask.
/// Returns false on wrong comm id, a different echoed mask, or short length.
bool parse_get_values_selective(const std::vector<uint8_t>& payload, Values& out);

/// Reassembles one CAN-forwarded reply: FILL_RX_BUFFER frames carry
/// [offset][up to 7 bytes], then PROCESS_RX_BUFFER carries
/// [sender][send_mode][len_hi][len_lo][crc_hi][crc_lo]. Replies of <= 6 bytes
/// come in a single PROCESS_SHORT_BUFFER [sender][send_mode][payload...].
/// Only one reply may be in flight per destination id: frames from two
/// senders would interleave into the same buffer.
class CanRxBuffer {
public:
  /// Feed one frame addressed to us. Returns true when a complete reply with
  /// a valid CRC is in `payload`, with `sender` the replying VESC's id.
  bool feed(CanId cmd, const uint8_t* data, uint8_t dlc,
            std::vector<uint8_t>& payload, uint8_t& sender);

private:
  std::array<uint8_t, 256> buf_{};
};

}  // namespace robochief_ros2_control::vesc
