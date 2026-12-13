// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "robochief_ros2_control/vesc_packet.hpp"
#include "robochief_ros2_control/vesc_serial_packet.hpp"

using namespace robochief_ros2_control::vesc;

TEST(VescPacket, Crc16XmodemKnownVector) {
  const uint8_t data[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(crc16(data, sizeof(data)), 0x31C3);
}

TEST(VescPacket, MakeGetValuesSelective) {
  // mask 0x0002218C: bits 2, 3, 7, 8, 13, 17
  EXPECT_EQ(make_get_values_selective(),
            (std::vector<uint8_t>{50, 0x00, 0x02, 0x21, 0x8C}));
}

// Synthetic reply in the 24-byte layout (the 2026-09-29 capture from VESC 3
// predates bit 3; replace with a real capture once the test robot runs this mask):
// current_motor 0, current_in 0, rpm 0, v_in 39.0 V, tacho 4, id 3.
static const std::vector<uint8_t> kReply = {
    0x32, 0x00, 0x02, 0x21, 0x8C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x86, 0x00, 0x00, 0x00, 0x04, 0x03};

TEST(VescPacket, ParseReply) {
  Values v;
  ASSERT_TRUE(parse_get_values_selective(kReply, v));
  EXPECT_FLOAT_EQ(v.current_motor, 0.0f);
  EXPECT_FLOAT_EQ(v.current_in, 0.0f);
  EXPECT_FLOAT_EQ(v.erpm, 0.0f);
  EXPECT_NEAR(v.v_in, 39.0f, 1e-4);
  EXPECT_EQ(v.tachometer, 4);
  EXPECT_EQ(v.controller_id, 3);
}

TEST(VescPacket, ParseSignedFields) {
  std::vector<uint8_t> p = kReply;
  // current_motor -12.34 A, current_in -3.21 A (regen), rpm -2000, tacho -7
  const uint8_t cur[] = {0xFF, 0xFF, 0xFB, 0x2E}, cin[] = {0xFF, 0xFF, 0xFE, 0xBF},
                rpm[] = {0xFF, 0xFF, 0xF8, 0x30}, tach[] = {0xFF, 0xFF, 0xFF, 0xF9};
  std::copy(cur, cur + 4, p.begin() + 5);
  std::copy(cin, cin + 4, p.begin() + 9);
  std::copy(rpm, rpm + 4, p.begin() + 13);
  std::copy(tach, tach + 4, p.begin() + 19);
  Values v;
  ASSERT_TRUE(parse_get_values_selective(p, v));
  EXPECT_NEAR(v.current_motor, -12.34f, 1e-4);
  EXPECT_NEAR(v.current_in, -3.21f, 1e-4);
  EXPECT_FLOAT_EQ(v.erpm, -2000.0f);
  EXPECT_EQ(v.tachometer, -7);
}

TEST(VescPacket, ParseRejects) {
  Values v;
  EXPECT_FALSE(parse_get_values_selective({kReply.begin(), kReply.end() - 1}, v));
  std::vector<uint8_t> p = kReply;
  p[0] = 4;
  EXPECT_FALSE(parse_get_values_selective(p, v));
  p = kReply;
  p[4] = 0x84;  // old mask (no bit 3) echoed: layout would not match
  EXPECT_FALSE(parse_get_values_selective(p, v));
}

// Feed kReply the way the VESC sends it: 7-byte FILL_RX_BUFFER chunks, then
// PROCESS_RX_BUFFER with length and CRC.
static bool feed_reply(CanRxBuffer& rx, const std::vector<uint8_t>& reply, uint16_t crc,
                       std::vector<uint8_t>& out, uint8_t& sender) {
  for (size_t off = 0; off < reply.size(); off += 7) {
    uint8_t d[8] = {static_cast<uint8_t>(off)};
    const size_t n = std::min<size_t>(7, reply.size() - off);
    std::copy(reply.begin() + off, reply.begin() + off + n, d + 1);
    EXPECT_FALSE(rx.feed(CanId::FILL_RX_BUFFER, d, static_cast<uint8_t>(n + 1), out, sender));
  }
  const uint8_t proc[] = {3, 0, 0, static_cast<uint8_t>(reply.size()),
                          static_cast<uint8_t>(crc >> 8), static_cast<uint8_t>(crc)};
  return rx.feed(CanId::PROCESS_RX_BUFFER, proc, 6, out, sender);
}

TEST(VescPacket, CanRxBufferReassembles) {
  CanRxBuffer rx;
  std::vector<uint8_t> out;
  uint8_t sender = 0;
  ASSERT_TRUE(feed_reply(rx, kReply, crc16(kReply.data(), kReply.size()), out, sender));
  EXPECT_EQ(out, kReply);
  EXPECT_EQ(sender, 3);
}

TEST(VescPacket, CanRxBufferRejectsBadCrc) {
  CanRxBuffer rx;
  std::vector<uint8_t> out;
  uint8_t sender = 0;
  EXPECT_FALSE(feed_reply(rx, kReply, crc16(kReply.data(), kReply.size()) ^ 1, out, sender));
}

TEST(VescPacket, CanRxBufferShortBuffer) {
  CanRxBuffer rx;
  std::vector<uint8_t> out;
  uint8_t sender = 0;
  const uint8_t d[] = {2, 0, 0xAA, 0xBB};
  ASSERT_TRUE(rx.feed(CanId::PROCESS_SHORT_BUFFER, d, 4, out, sender));
  EXPECT_EQ(out, (std::vector<uint8_t>{0xAA, 0xBB}));
  EXPECT_EQ(sender, 2);
}

// ---- USB-serial path (VescSerialTransport), restored for A/B tests ----

TEST(VescSerialPacket, FrameShortPayload) {
  std::vector<uint8_t> payload = {0x04};
  auto framed = frame(payload);
  // [0x02][0x01][0x04][crc_hi][crc_lo][0x03]
  ASSERT_EQ(framed.size(), 6u);
  EXPECT_EQ(framed[0], 0x02u);
  EXPECT_EQ(framed[1], 0x01u);
  EXPECT_EQ(framed[2], 0x04u);
  EXPECT_EQ(framed[5], 0x03u);
}

TEST(VescSerialPacket, FrameDefragmentRoundTrip) {
  std::vector<uint8_t> payload = {0x04, 0x01, 0x02, 0x03};
  auto framed = frame(payload);

  std::vector<uint8_t> buffer = framed;
  auto payloads = defragment(buffer);
  ASSERT_EQ(payloads.size(), 1u);
  EXPECT_EQ(payloads[0], payload);
  EXPECT_TRUE(buffer.empty());
}

TEST(VescSerialPacket, DefragmentSplitFrame) {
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

TEST(VescSerialPacket, DefragmentGarbagePrefix) {
  std::vector<uint8_t> payload = {0x04};
  auto framed = frame(payload);

  std::vector<uint8_t> buffer = {0xAA, 0xBB, 0xCC, 0xFF};
  buffer.insert(buffer.end(), framed.begin(), framed.end());

  auto payloads = defragment(buffer);
  ASSERT_EQ(payloads.size(), 1u);
  EXPECT_EQ(payloads[0], payload);
}

TEST(VescSerialPacket, DefragmentBadCrcRejected) {
  std::vector<uint8_t> payload = {0x04};
  auto framed = frame(payload);
  // Corrupt the CRC byte
  framed[framed.size() - 3] ^= 0xFF;

  std::vector<uint8_t> buffer = framed;
  auto payloads = defragment(buffer);
  EXPECT_TRUE(payloads.empty());
}

TEST(VescSerialPacket, MakeSetRpmPositive) {
  auto payload = make_set_rpm(1234);
  // 1234 = 0x000004D2
  ASSERT_EQ(payload.size(), 5u);
  EXPECT_EQ(payload[0], static_cast<uint8_t>(CommId::SET_RPM));
  EXPECT_EQ(payload[1], 0x00u);
  EXPECT_EQ(payload[2], 0x00u);
  EXPECT_EQ(payload[3], 0x04u);
  EXPECT_EQ(payload[4], 0xD2u);
}

TEST(VescSerialPacket, MakeSetRpmNegative) {
  auto payload = make_set_rpm(-1);
  // -1 as int32 big-endian = 0xFFFFFFFF
  ASSERT_EQ(payload.size(), 5u);
  EXPECT_EQ(payload[0], static_cast<uint8_t>(CommId::SET_RPM));
  EXPECT_EQ(payload[1], 0xFFu);
  EXPECT_EQ(payload[2], 0xFFu);
  EXPECT_EQ(payload[3], 0xFFu);
  EXPECT_EQ(payload[4], 0xFFu);
}

TEST(VescSerialPacket, ParseGetValuesRoundTrip) {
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
  push_i32(400);    // current_in = 4.0 A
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
  EXPECT_NEAR(out.current_motor, 5.0f, 0.01f);
  EXPECT_NEAR(out.current_in, 4.0f, 0.01f);
  EXPECT_NEAR(out.erpm, 10000.0f, 0.1f);
  EXPECT_NEAR(out.v_in, 42.0f, 0.01f);
  EXPECT_EQ(out.tachometer, 5000);
  // Payload stops at fault_code: no sender id, so attribution must fall back.
  EXPECT_EQ(out.controller_id, -1);

  // Real VESC firmware continues with pid_pos (int32) then controller_id (u8)
  // at byte 58, and more after it -- 74 bytes on our VESCs.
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

TEST(VescSerialPacket, ParseGetValuesTooShortReturnsFalse) {
  std::vector<uint8_t> p = {static_cast<uint8_t>(CommId::GET_VALUES), 0x00, 0x01};
  Values out;
  EXPECT_FALSE(parse_get_values(p, out));
}

TEST(VescSerialPacket, ParseGetValuesWrongIdReturnsFalse) {
  std::vector<uint8_t> p(54, 0x00);
  p[0] = 0x99;  // wrong comm_id
  Values out;
  EXPECT_FALSE(parse_get_values(p, out));
}
