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

std::vector<uint8_t> frame(const std::vector<uint8_t>& payload) {
  std::vector<uint8_t> out;
  size_t len = payload.size();
  if (len <= 255) {
    out.reserve(len + 5);
    out.push_back(0x02);
    out.push_back(static_cast<uint8_t>(len));
  } else {
    out.reserve(len + 6);
    out.push_back(0x03);
    out.push_back(static_cast<uint8_t>((len >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(len & 0xFF));
  }
  out.insert(out.end(), payload.begin(), payload.end());
  uint16_t crc = crc16(payload.data(), payload.size());
  out.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>(crc & 0xFF));
  out.push_back(0x03);
  return out;
}

std::vector<std::vector<uint8_t>> defragment(std::vector<uint8_t>& buffer) {
  std::vector<std::vector<uint8_t>> results;

  size_t pos = 0;
  while (pos < buffer.size()) {
    // Find start byte
    if (buffer[pos] != 0x02 && buffer[pos] != 0x03) {
      ++pos;
      continue;
    }

    uint8_t start = buffer[pos];
    size_t header_len = 0;
    size_t payload_len = 0;

    if (start == 0x02) {
      // Short frame: [0x02][len_u8][payload][crc_hi][crc_lo][0x03]
      if (pos + 2 > buffer.size()) break;  // need at least len byte
      payload_len = buffer[pos + 1];
      header_len = 2;
    } else {
      // Long frame: [0x03][len_hi][len_lo][payload][crc_hi][crc_lo][0x03]
      if (pos + 3 > buffer.size()) break;
      payload_len = (static_cast<size_t>(buffer[pos + 1]) << 8) | buffer[pos + 2];
      header_len = 3;
    }

    // Total frame size: header + payload + 2 (crc) + 1 (end)
    size_t frame_size = header_len + payload_len + 3;
    if (pos + frame_size > buffer.size()) break;  // incomplete

    // Check end byte
    size_t end_pos = pos + header_len + payload_len + 2;
    if (buffer[end_pos] != 0x03) {
      ++pos;
      continue;
    }

    // Validate CRC
    const uint8_t* payload_ptr = buffer.data() + pos + header_len;
    uint16_t expected_crc = crc16(payload_ptr, payload_len);
    uint8_t crc_hi = buffer[pos + header_len + payload_len];
    uint8_t crc_lo = buffer[pos + header_len + payload_len + 1];
    uint16_t actual_crc = (static_cast<uint16_t>(crc_hi) << 8) | crc_lo;

    if (expected_crc == actual_crc) {
      results.emplace_back(payload_ptr, payload_ptr + payload_len);
    }
    // Whether CRC good or bad, advance past this frame
    pos += frame_size;
  }

  // Remove consumed bytes
  buffer.erase(buffer.begin(), buffer.begin() + static_cast<ptrdiff_t>(pos));
  return results;
}

std::vector<uint8_t> wrap_forward_can(uint8_t can_id, const std::vector<uint8_t>& inner) {
  std::vector<uint8_t> payload;
  payload.reserve(2 + inner.size());
  payload.push_back(static_cast<uint8_t>(CommId::FORWARD_CAN));
  payload.push_back(can_id);
  payload.insert(payload.end(), inner.begin(), inner.end());
  return payload;
}

std::vector<uint8_t> make_set_rpm(int32_t erpm) {
  std::vector<uint8_t> payload(5);
  payload[0] = static_cast<uint8_t>(CommId::SET_RPM);
  uint32_t val = htobe32(static_cast<uint32_t>(erpm));
  std::memcpy(&payload[1], &val, 4);
  return payload;
}

std::vector<uint8_t> make_set_current(float amps) {
  std::vector<uint8_t> payload(5);
  payload[0] = static_cast<uint8_t>(CommId::SET_CURRENT);
  int32_t scaled = static_cast<int32_t>(amps * 100.0f);
  uint32_t val = htobe32(static_cast<uint32_t>(scaled));
  std::memcpy(&payload[1], &val, 4);
  return payload;
}

std::vector<uint8_t> make_get_values() {
  return {static_cast<uint8_t>(CommId::GET_VALUES)};
}

bool parse_get_values(const std::vector<uint8_t>& payload, Values& out) {
  // Minimum size: 1 (comm_id) + 2+2+4+4+4+4+2+4+2+4+4+4+4+4+4+1 = 54
  constexpr size_t kMinLen = 54;
  if (payload.size() < kMinLen) return false;
  if (payload[0] != static_cast<uint8_t>(CommId::GET_VALUES)) return false;

  size_t i = 1;

  auto read_i16 = [&]() -> int16_t {
    uint16_t raw;
    std::memcpy(&raw, &payload[i], 2);
    i += 2;
    return static_cast<int16_t>(be16toh(raw));
  };

  auto read_i32 = [&]() -> int32_t {
    uint32_t raw;
    std::memcpy(&raw, &payload[i], 4);
    i += 4;
    return static_cast<int32_t>(be32toh(raw));
  };

  auto read_u8 = [&]() -> uint8_t {
    return payload[i++];
  };

  out.temp_mos      = read_i16() / 10.0f;
  out.temp_motor    = read_i16() / 10.0f;
  out.current_motor = read_i32() / 100.0f;
  read_i32();  // current_in
  read_i32();  // id
  read_i32();  // iq
  out.duty_cycle    = read_i16() / 1000.0f;
  out.erpm          = static_cast<float>(read_i32());
  out.v_in          = read_i16() / 10.0f;
  read_i32();  // amp_hours
  read_i32();  // amp_hours_charged
  read_i32();  // watt_hours
  read_i32();  // watt_hours_charged
  out.tachometer    = read_i32();
  out.tachometer_abs = read_i32();
  out.fault_code    = read_u8();

  out.controller_id = -1;
  if (payload.size() >= i + 5) {
    read_i32();  // pid_pos
    out.controller_id = read_u8();
  }

  return true;
}

}  // namespace robochief_ros2_control::vesc
