#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "robochief_ros2_control/vesc_packet.hpp"

using namespace robochief_ros2_control::vesc;

TEST(VescPacket, Crc16XmodemKnownVector) {
  const uint8_t data[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(crc16(data, sizeof(data)), 0x31C3);
}

TEST(VescPacket, MakeGetValuesSelective) {
  EXPECT_EQ(make_get_values_selective(),
            (std::vector<uint8_t>{50, 0x00, 0x02, 0x21, 0x84}));
}

// A reply captured from VESC 3 on rc99 (2026-09-29), robot at rest.
static const std::vector<uint8_t> kReply = {
    0x32, 0x00, 0x02, 0x21, 0x84, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x01, 0x86, 0x00, 0x00, 0x00, 0x04, 0x03};

TEST(VescPacket, ParseCapturedReply) {
  Values v;
  ASSERT_TRUE(parse_get_values_selective(kReply, v));
  EXPECT_FLOAT_EQ(v.current_motor, 0.0f);
  EXPECT_FLOAT_EQ(v.erpm, 0.0f);
  EXPECT_NEAR(v.v_in, 39.0f, 1e-4);
  EXPECT_EQ(v.tachometer, 4);
  EXPECT_EQ(v.controller_id, 3);
}

TEST(VescPacket, ParseSignedFields) {
  std::vector<uint8_t> p = kReply;
  // current -12.34 A, rpm -2000, tacho -7
  const uint8_t cur[] = {0xFF, 0xFF, 0xFB, 0x2E}, rpm[] = {0xFF, 0xFF, 0xF8, 0x30},
                tach[] = {0xFF, 0xFF, 0xFF, 0xF9};
  std::copy(cur, cur + 4, p.begin() + 5);
  std::copy(rpm, rpm + 4, p.begin() + 9);
  std::copy(tach, tach + 4, p.begin() + 15);
  Values v;
  ASSERT_TRUE(parse_get_values_selective(p, v));
  EXPECT_NEAR(v.current_motor, -12.34f, 1e-4);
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
  p[4] = 0x85;  // different mask echoed: layout would not match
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
