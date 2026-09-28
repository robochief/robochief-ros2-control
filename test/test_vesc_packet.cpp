#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "robochief_ros2_control/vesc_packet.hpp"

using namespace robochief_ros2_control::vesc;

TEST(VescPacket, Crc16XmodemKnownVector) {
  // "123456789" -> 0x31C3 (CRC-16/XMODEM standard test vector)
  const uint8_t data[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(crc16(data, 9), static_cast<uint16_t>(0x31C3));
}

TEST(VescPacket, FrameShortPayload) {
  std::vector<uint8_t> payload = {0x04};
  auto framed = frame(payload);
  // [0x02][0x01][0x04][crc_hi][crc_lo][0x03]
  ASSERT_EQ(framed.size(), 6u);
  EXPECT_EQ(framed[0], 0x02u);
  EXPECT_EQ(framed[1], 0x01u);
  EXPECT_EQ(framed[2], 0x04u);
  EXPECT_EQ(framed[5], 0x03u);
}

TEST(VescPacket, FrameDefragmentRoundTrip) {
  std::vector<uint8_t> payload = {0x04, 0x01, 0x02, 0x03};
  auto framed = frame(payload);

  std::vector<uint8_t> buffer = framed;
  auto payloads = defragment(buffer);
  ASSERT_EQ(payloads.size(), 1u);
  EXPECT_EQ(payloads[0], payload);
  EXPECT_TRUE(buffer.empty());
}

TEST(VescPacket, DefragmentSplitFrame) {
  std::vector<uint8_t> payload = {0x08, 0x00, 0x00, 0x04, 0xD2};
  auto framed = frame(payload);

  // Feed first half
  size_t half = framed.size() / 2;
  std::vector<uint8_t> buffer(framed.begin(), framed.begin() + static_cast<ptrdiff_t>(half));
  auto payloads = defragment(buffer);
  EXPECT_TRUE(payloads.empty());

  // Feed rest
  buffer.insert(buffer.end(), framed.begin() + static_cast<ptrdiff_t>(half), framed.end());
  payloads = defragment(buffer);
  ASSERT_EQ(payloads.size(), 1u);
  EXPECT_EQ(payloads[0], payload);
}

TEST(VescPacket, DefragmentGarbagePrefix) {
  std::vector<uint8_t> payload = {0x04};
  auto framed = frame(payload);

  std::vector<uint8_t> buffer = {0xAA, 0xBB, 0xCC, 0xFF};
  buffer.insert(buffer.end(), framed.begin(), framed.end());

  auto payloads = defragment(buffer);
  ASSERT_EQ(payloads.size(), 1u);
  EXPECT_EQ(payloads[0], payload);
}

TEST(VescPacket, DefragmentBadCrcRejected) {
  std::vector<uint8_t> payload = {0x04};
  auto framed = frame(payload);
  // Corrupt the CRC byte
  framed[framed.size() - 3] ^= 0xFF;

  std::vector<uint8_t> buffer = framed;
  auto payloads = defragment(buffer);
  EXPECT_TRUE(payloads.empty());
}

TEST(VescPacket, MakeSetRpmPositive) {
  auto payload = make_set_rpm(1234);
  // 1234 = 0x000004D2
  ASSERT_EQ(payload.size(), 5u);
  EXPECT_EQ(payload[0], static_cast<uint8_t>(CommId::SET_RPM));
  EXPECT_EQ(payload[1], 0x00u);
  EXPECT_EQ(payload[2], 0x00u);
  EXPECT_EQ(payload[3], 0x04u);
  EXPECT_EQ(payload[4], 0xD2u);
}

TEST(VescPacket, MakeSetRpmNegative) {
  auto payload = make_set_rpm(-1);
  // -1 as int32 big-endian = 0xFFFFFFFF
  ASSERT_EQ(payload.size(), 5u);
  EXPECT_EQ(payload[0], static_cast<uint8_t>(CommId::SET_RPM));
  EXPECT_EQ(payload[1], 0xFFu);
  EXPECT_EQ(payload[2], 0xFFu);
  EXPECT_EQ(payload[3], 0xFFu);
  EXPECT_EQ(payload[4], 0xFFu);
}

TEST(VescPacket, ParseGetValuesRoundTrip) {
  std::vector<uint8_t> p;

  auto push_u8 = [&](uint8_t v) { p.push_back(v); };
  auto push_i16 = [&](int16_t v) {
    p.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    p.push_back(static_cast<uint8_t>(v & 0xFF));
  };
  auto push_i32 = [&](int32_t v) {
    p.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
    p.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
    p.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    p.push_back(static_cast<uint8_t>(v & 0xFF));
  };

  push_u8(static_cast<uint8_t>(CommId::GET_VALUES));
  push_i16(250);    // temp_mos = 25.0 C
  push_i16(300);    // temp_motor = 30.0 C
  push_i32(500);    // current_motor = 5.0 A
  push_i32(400);    // current_in (skip)
  push_i32(0);      // id (skip)
  push_i32(0);      // iq (skip)
  push_i16(100);    // duty_cycle = 0.1
  push_i32(10000);  // erpm = 10000
  push_i16(420);    // v_in = 42.0 V
  push_i32(0);      // amp_hours (skip)
  push_i32(0);      // amp_hours_charged (skip)
  push_i32(0);      // watt_hours (skip)
  push_i32(0);      // watt_hours_charged (skip)
  push_i32(5000);   // tachometer
  push_i32(5000);   // tachometer_abs
  push_u8(0);       // fault_code

  Values out;
  ASSERT_TRUE(parse_get_values(p, out));
  EXPECT_NEAR(out.temp_mos, 25.0f, 0.01f);
  EXPECT_NEAR(out.temp_motor, 30.0f, 0.01f);
  EXPECT_NEAR(out.current_motor, 5.0f, 0.01f);
  EXPECT_NEAR(out.duty_cycle, 0.1f, 0.001f);
  EXPECT_NEAR(out.erpm, 10000.0f, 0.1f);
  EXPECT_NEAR(out.v_in, 42.0f, 0.01f);
  EXPECT_EQ(out.tachometer, 5000);
  EXPECT_EQ(out.tachometer_abs, 5000);
  EXPECT_EQ(out.fault_code, 0u);
  // Payload stops at fault_code: no sender id, so attribution must fall back.
  EXPECT_EQ(out.controller_id, -1);

  // Real VESC firmware continues with pid_pos (int32) then controller_id (u8)
  // at byte 58, and more after it -- 74 bytes on rc07's VESCs.
  push_i32(0);                        // pid_pos
  push_u8(3);                         // controller_id
  while (p.size() < 74) push_u8(0xAA);  // trailing fields, ignored
  ASSERT_EQ(p.size(), 74u);
  EXPECT_EQ(p[58], 3);
  Values full;
  ASSERT_TRUE(parse_get_values(p, full));
  EXPECT_EQ(full.controller_id, 3);
  EXPECT_NEAR(full.erpm, 10000.0f, 0.1f);  // earlier fields unaffected
}

TEST(VescPacket, ParseGetValuesTooShortReturnsFalse) {
  std::vector<uint8_t> p = {static_cast<uint8_t>(CommId::GET_VALUES), 0x00, 0x01};
  Values out;
  EXPECT_FALSE(parse_get_values(p, out));
}

TEST(VescPacket, ParseGetValuesWrongIdReturnsFalse) {
  std::vector<uint8_t> p(54, 0x00);
  p[0] = 0x99;  // wrong comm_id
  Values out;
  EXPECT_FALSE(parse_get_values(p, out));
}
