#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

/// CRTP (Crazyflie Real-Time Protocol) framing and the log subsystem's V2
/// commands, as implemented by crazyflie-firmware src/modules/src/log.c.
/// Pure functions, no I/O, so the protocol can be unit-tested without a
/// Crazyflie. Every packet is one USB bulk transfer: [header][payload...].
namespace robochief_ros2_control::crtp {

constexpr uint8_t kPortParam = 2;
constexpr uint8_t kChanParamMisc = 3;
constexpr uint8_t kMiscSetByName = 0;
constexpr uint8_t kParamUint8 = 0x08;

constexpr uint8_t kPortLog = 5;
constexpr uint8_t kChanToc = 0;
constexpr uint8_t kChanControl = 1;
constexpr uint8_t kChanData = 2;

constexpr uint8_t kCmdTocItemV2 = 2;
constexpr uint8_t kCmdTocInfoV2 = 3;

constexpr uint8_t kCtrlReset = 5;
constexpr uint8_t kCtrlCreateBlockV2 = 6;
constexpr uint8_t kCtrlStartBlockV2 = 8;

constexpr uint8_t kLogFloat = 7;
constexpr size_t kMaxPayload = 30;

/// Host -> Crazyflie header: port in the high nibble, channel in the low two
/// bits, bits 2-3 set the way cflib sets them.
inline uint8_t header(uint8_t port, uint8_t channel) {
  return static_cast<uint8_t>(((port & 0x0F) << 4) | (0x3 << 2) | (channel & 0x03));
}
inline uint8_t port_of(uint8_t h) { return static_cast<uint8_t>(h >> 4); }
inline uint8_t channel_of(uint8_t h) { return static_cast<uint8_t>(h & 0x03); }

inline bool is(const uint8_t* pkt, size_t n, uint8_t port, uint8_t channel) {
  return n >= 1 && port_of(pkt[0]) == port && channel_of(pkt[0]) == channel;
}

// ---- builders: complete wire packets, header included --------------------

inline std::vector<uint8_t> make_reset() {
  return {header(kPortLog, kChanControl), kCtrlReset};
}

inline std::vector<uint8_t> make_toc_info_v2() {
  return {header(kPortLog, kChanToc), kCmdTocInfoV2};
}

inline std::vector<uint8_t> make_toc_item_v2(uint16_t id) {
  return {header(kPortLog, kChanToc), kCmdTocItemV2,
          static_cast<uint8_t>(id & 0xFF), static_cast<uint8_t>(id >> 8)};
}

/// One op per variable: [type][id u16 LE]. Returns empty if the block would not
/// fit in one packet, or if an id is 255: the firmware reads a V2 op with
/// id == 255 as a raw memory address, not a TOC variable.
inline std::vector<uint8_t> make_create_block_v2(uint8_t block,
                                                 const std::vector<uint16_t>& ids,
                                                 uint8_t type = kLogFloat) {
  std::vector<uint8_t> p{header(kPortLog, kChanControl), kCtrlCreateBlockV2, block};
  for (uint16_t id : ids) {
    if (id == 255) return {};
    p.push_back(type);
    p.push_back(static_cast<uint8_t>(id & 0xFF));
    p.push_back(static_cast<uint8_t>(id >> 8));
  }
  if (p.size() - 1 > kMaxPayload) return {};
  return p;
}

inline std::vector<uint8_t> make_start_block_v2(uint8_t block, uint16_t period_ms) {
  return {header(kPortLog, kChanControl), kCtrlStartBlockV2, block,
          static_cast<uint8_t>(period_ms & 0xFF), static_cast<uint8_t>(period_ms >> 8)};
}

/// Write a uint8 parameter by name, no TOC needed: [0]["group\0"]["name\0"][type][value].
/// Firmware without the parameter only answers ENOENT.
inline std::vector<uint8_t> make_set_param_u8(const std::string& group, const std::string& name,
                                              uint8_t value) {
  std::vector<uint8_t> p{header(kPortParam, kChanParamMisc), kMiscSetByName};
  p.insert(p.end(), group.begin(), group.end());
  p.push_back(0);
  p.insert(p.end(), name.begin(), name.end());
  p.push_back(0);
  p.push_back(kParamUint8);
  p.push_back(value);
  return p;
}

// ---- parsers: take the complete wire packet ------------------------------

struct TocInfo {
  uint16_t count{0};
  uint32_t crc{0};
};

/// [3][count u16][crc u32][max_blocks][max_ops]
inline bool parse_toc_info_v2(const uint8_t* pkt, size_t n, TocInfo& out) {
  if (!is(pkt, n, kPortLog, kChanToc) || n < 1 + 7 || pkt[1] != kCmdTocInfoV2) return false;
  out.count = static_cast<uint16_t>(pkt[2] | (pkt[3] << 8));
  out.crc = static_cast<uint32_t>(pkt[4]) | (static_cast<uint32_t>(pkt[5]) << 8) |
            (static_cast<uint32_t>(pkt[6]) << 16) | (static_cast<uint32_t>(pkt[7]) << 24);
  return true;
}

struct TocItem {
  uint16_t id{0};
  uint8_t type{0};
  std::string group;
  std::string name;
};

/// [2][id u16][type]["group\0"]["name\0"]. An out-of-range id gets a bare [2]
/// back, which fails here.
inline bool parse_toc_item_v2(const uint8_t* pkt, size_t n, TocItem& out) {
  if (!is(pkt, n, kPortLog, kChanToc) || n < 1 + 4 || pkt[1] != kCmdTocItemV2) return false;
  out.id = static_cast<uint16_t>(pkt[2] | (pkt[3] << 8));
  out.type = pkt[4];
  const char* s = reinterpret_cast<const char*>(pkt + 5);
  size_t rem = n - 5;
  const size_t g = strnlen(s, rem);
  if (g >= rem) return false;          // group not terminated inside the packet
  out.group.assign(s, g);
  s += g + 1;
  rem -= g + 1;
  const size_t k = strnlen(s, rem);
  if (k >= rem) return false;          // name not terminated inside the packet
  out.name.assign(s, k);
  return true;
}

/// Control replies: [cmd][block][ret]. Returns true and sets ret if pkt is the
/// reply to `cmd`.
inline bool parse_control_reply(const uint8_t* pkt, size_t n, uint8_t cmd, uint8_t& ret) {
  if (!is(pkt, n, kPortLog, kChanControl) || n < 1 + 3 || pkt[1] != cmd) return false;
  ret = pkt[3];
  return true;
}

/// Log data: [block][timestamp ms, u24 LE][nvars little-endian floats].
inline bool parse_log_data(const uint8_t* pkt, size_t n, uint8_t block, size_t nvars,
                           float* out, uint32_t& timestamp_ms) {
  if (!is(pkt, n, kPortLog, kChanData) || n < 1 + 4 + 4 * nvars || pkt[1] != block) {
    return false;
  }
  timestamp_ms = static_cast<uint32_t>(pkt[2]) | (static_cast<uint32_t>(pkt[3]) << 8) |
                 (static_cast<uint32_t>(pkt[4]) << 16);
  std::memcpy(out, pkt + 5, 4 * nvars);  // Crazyflie (ARM) and host are both little-endian
  return true;
}

}  // namespace robochief_ros2_control::crtp
