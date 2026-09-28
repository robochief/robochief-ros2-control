#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace robochief_ros2_control::vesc {

enum class CommId : uint8_t {
  GET_VALUES  = 4,
  SET_CURRENT = 6,
  SET_RPM     = 8,
  FORWARD_CAN = 34,
};

struct Values {
  // Temperatures: raw int16 / 10 (degrees C)
  float    temp_mos       = 0.0f;
  float    temp_motor     = 0.0f;
  // Currents: raw int32 / 100 (amperes)
  float    current_motor  = 0.0f;
  // Duty cycle: raw int16 / 1000 (0..1)
  float    duty_cycle     = 0.0f;
  // ERPM: raw int32, direct (electrical RPM)
  float    erpm           = 0.0f;
  // Input voltage: raw int16 / 10 (volts)
  float    v_in           = 0.0f;
  // Tachometer: raw int32, direct (eRPM pulses)
  int32_t  tachometer     = 0;
  int32_t  tachometer_abs = 0;
  // Fault code: uint8
  uint32_t fault_code     = 0;
  // controller_id of the VESC that sent this reply (payload byte 58, after
  // pid_pos), or -1 if the payload stops short of it. Lets a reply be
  // attributed to its wheel directly instead of by arrival order. Verified on
  // rc07's VESCs: 74-byte payload, byte 58 == each wheel's CAN id.
  int      controller_id  = -1;
};

/// CRC-16/XMODEM: poly=0x1021, init=0x0000, no reflect, no final XOR.
uint16_t crc16(const uint8_t* data, size_t len);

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

/// Build SET_CURRENT payload: [SET_CURRENT(6)][amps*100 as big-endian int32]
std::vector<uint8_t> make_set_current(float amps);

/// Build GET_VALUES payload: [GET_VALUES(4)]
std::vector<uint8_t> make_get_values();

/// Parse a COMM_GET_VALUES reply payload (first byte must be comm_id=4).
/// Returns false on length mismatch or wrong comm_id.
bool parse_get_values(const std::vector<uint8_t>& payload, Values& out);

}  // namespace robochief_ros2_control::vesc
