#include <gtest/gtest.h>

#include <cstring>
#include <vector>

#include "robochief_ros2_control/crtp.hpp"

using namespace robochief_ros2_control::crtp;

// Replies are written out byte-for-byte as crazyflie-firmware log.c builds
// them (header = CRTP_HEADER(port, channel) = port << 4 | channel), so the
// parsers are checked against the firmware's format, not against our builders.

TEST(Crtp, HeaderCarriesPortChannelAndLinkBits) {
  EXPECT_EQ(header(kPortLog, kChanControl), 0x5D);  // 0101 11 01, as cflib sends it
  EXPECT_EQ(port_of(0x52), kPortLog);               // firmware sends no link bits
  EXPECT_EQ(channel_of(0x52), kChanData);
}

TEST(Crtp, TocInfoV2) {
  const std::vector<uint8_t> r{0x50, 3, 0x2C, 0x01, 0xEF, 0xBE, 0xAD, 0xDE, 16, 128};
  TocInfo info;
  ASSERT_TRUE(parse_toc_info_v2(r.data(), r.size(), info));
  EXPECT_EQ(info.count, 300);
  EXPECT_EQ(info.crc, 0xDEADBEEFu);
}

TEST(Crtp, TocItemV2) {
  // [2][id=0x012A][type FLOAT]["gyro\0"]["z\0"]
  const std::vector<uint8_t> r{0x50, 2, 0x2A, 0x01, 7, 'g', 'y', 'r', 'o', 0, 'z', 0};
  TocItem it;
  ASSERT_TRUE(parse_toc_item_v2(r.data(), r.size(), it));
  EXPECT_EQ(it.id, 0x012A);
  EXPECT_EQ(it.type, kLogFloat);
  EXPECT_EQ(it.group, "gyro");
  EXPECT_EQ(it.name, "z");
}

TEST(Crtp, TocItemRejectsOutOfRangeAndUnterminated) {
  TocItem it;
  const std::vector<uint8_t> out_of_range{0x50, 2};  // firmware's bare reply
  EXPECT_FALSE(parse_toc_item_v2(out_of_range.data(), out_of_range.size(), it));
  const std::vector<uint8_t> cut{0x50, 2, 1, 0, 7, 'g', 'y', 'r', 'o', 0, 'z'};
  EXPECT_FALSE(parse_toc_item_v2(cut.data(), cut.size(), it));
  const std::vector<uint8_t> wrong_channel{0x51, 2, 1, 0, 7, 'a', 0, 'b', 0};
  EXPECT_FALSE(parse_toc_item_v2(wrong_channel.data(), wrong_channel.size(), it));
}

TEST(Crtp, CreateBlockV2Layout) {
  const auto p = make_create_block_v2(1, {0x0102, 0x0003});
  const std::vector<uint8_t> want{0x5D, kCtrlCreateBlockV2, 1, kLogFloat, 0x02, 0x01,
                                  kLogFloat, 0x03, 0x00};
  EXPECT_EQ(p, want);
}

TEST(Crtp, CreateBlockV2RefusesId255AndOverflow) {
  EXPECT_TRUE(make_create_block_v2(1, {10, 255}).empty());  // firmware: 255 = memory address
  EXPECT_FALSE(make_create_block_v2(1, std::vector<uint16_t>(9, 1)).empty());  // 2+27 = 29 bytes
  EXPECT_TRUE(make_create_block_v2(1, std::vector<uint16_t>(10, 1)).empty());  // 32 > 30
}

TEST(Crtp, StartBlockV2PeriodIsMillisecondsLE) {
  const std::vector<uint8_t> want{0x5D, kCtrlStartBlockV2, 1, 0x02, 0x00};
  EXPECT_EQ(make_start_block_v2(1, 2), want);
}

TEST(Crtp, ControlReply) {
  const std::vector<uint8_t> ok{0x51, kCtrlCreateBlockV2, 1, 0};
  const std::vector<uint8_t> eexist{0x51, kCtrlCreateBlockV2, 1, 17};
  uint8_t ret = 99;
  ASSERT_TRUE(parse_control_reply(ok.data(), ok.size(), kCtrlCreateBlockV2, ret));
  EXPECT_EQ(ret, 0);
  ASSERT_TRUE(parse_control_reply(eexist.data(), eexist.size(), kCtrlCreateBlockV2, ret));
  EXPECT_EQ(ret, 17);
  EXPECT_FALSE(parse_control_reply(ok.data(), ok.size(), kCtrlStartBlockV2, ret));
}

TEST(Crtp, LogDataSixFloats) {
  const float vals[6] = {0.01f, -0.02f, 1.0f, 12.5f, -3.25f, 0.5f};
  std::vector<uint8_t> r{0x52, 1, 0x10, 0x27, 0x00};  // block 1, t = 10000 ms
  r.resize(5 + sizeof(vals));
  std::memcpy(r.data() + 5, vals, sizeof(vals));
  float out[6];
  uint32_t t = 0;
  ASSERT_TRUE(parse_log_data(r.data(), r.size(), 1, 6, out, t));
  EXPECT_EQ(t, 10000u);
  for (int i = 0; i < 6; ++i) EXPECT_FLOAT_EQ(out[i], vals[i]);
  EXPECT_FALSE(parse_log_data(r.data(), r.size(), 2, 6, out, t));      // other block
  EXPECT_FALSE(parse_log_data(r.data(), r.size() - 1, 1, 6, out, t));  // truncated
}

TEST(Crtp, SetParamByNameLayout) {
  // paramSetByName in param_logic.c: [0]["group\0"]["name\0"][type][value]
  const std::vector<uint8_t> want{0x2F, 0, 'l', 'e', 'd', 0, 'o', 'n', 0, 0x08, 100};
  EXPECT_EQ(make_set_param_u8("led", "on", 100), want);
}
