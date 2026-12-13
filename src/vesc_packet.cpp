// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include "robochief_ros2_control/vesc_packet.hpp"

#include <endian.h>

#include <cstring>

namespace robochief_ros2_control::vesc {

uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0x0000;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int j = 0; j < 8; ++j) {
      if (crc & 0x8000) {
        crc = (crc << 1) ^ 0x1021;
      } else {
        crc <<= 1;
      }
    }
  }
  return crc;
}

std::vector<uint8_t> make_get_values_selective() {
  std::vector<uint8_t> payload(5);
  payload[0] = kCommGetValuesSelective;
  const uint32_t mask = htobe32(kTelemetryMask);
  std::memcpy(&payload[1], &mask, 4);
  return payload;
}

bool parse_get_values_selective(const std::vector<uint8_t>& payload, Values& out) {
  // [comm][mask u32][current i32][current_in i32][rpm i32][v_in i16][tacho i32][id u8]
  constexpr size_t kLen = 1 + 4 + 4 + 4 + 4 + 2 + 4 + 1;
  if (payload.size() < kLen || payload[0] != kCommGetValuesSelective) return false;

  size_t i = 1;
  auto read_i32 = [&]() {
    uint32_t raw;
    std::memcpy(&raw, &payload[i], 4);
    i += 4;
    return static_cast<int32_t>(be32toh(raw));
  };
  auto read_i16 = [&]() {
    uint16_t raw;
    std::memcpy(&raw, &payload[i], 2);
    i += 2;
    return static_cast<int16_t>(be16toh(raw));
  };

  if (static_cast<uint32_t>(read_i32()) != kTelemetryMask) return false;
  out.current_motor = read_i32() / 100.0f;
  out.current_in    = read_i32() / 100.0f;
  out.erpm          = static_cast<float>(read_i32());
  out.v_in          = read_i16() / 10.0f;
  out.tachometer    = read_i32();
  out.controller_id = payload[i];
  return true;
}

bool CanRxBuffer::feed(CanId cmd, const uint8_t* data, uint8_t dlc,
                       std::vector<uint8_t>& payload, uint8_t& sender) {
  switch (cmd) {
    case CanId::FILL_RX_BUFFER:
      if (dlc < 2 || data[0] + (dlc - 1u) > buf_.size()) return false;
      std::memcpy(&buf_[data[0]], data + 1, dlc - 1);
      return false;
    case CanId::PROCESS_RX_BUFFER: {
      if (dlc < 6) return false;
      const size_t len = (static_cast<size_t>(data[2]) << 8) | data[3];
      const uint16_t crc = static_cast<uint16_t>((data[4] << 8) | data[5]);
      if (len > buf_.size() || crc16(buf_.data(), len) != crc) return false;
      payload.assign(buf_.begin(), buf_.begin() + static_cast<ptrdiff_t>(len));
      sender = data[0];
      return true;
    }
    case CanId::PROCESS_SHORT_BUFFER:
      if (dlc < 3) return false;
      payload.assign(data + 2, data + dlc);
      sender = data[0];
      return true;
    default:
      return false;
  }
}

}  // namespace robochief_ros2_control::vesc
