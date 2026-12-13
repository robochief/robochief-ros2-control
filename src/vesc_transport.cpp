// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include "robochief_ros2_control/vesc_transport.hpp"

#include <errno.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <ctime>

namespace robochief_ros2_control {

// Our node id on the VESC bus: the destination of every telemetry reply, so
// it must not be any VESC's controller id.
constexpr uint8_t kHostId = 100;

// A telemetry request is abandoned if its reply has not arrived within this
// long, and the round-robin moves on -- this is purely how long a DEAD wheel
// may hold up the other two. Measured on the robot: 1.0 ms median,
// 1.08 ms p99, 1.16 ms worst round trip, so 5 ms never abandons a healthy one.
constexpr int64_t kTelemTimeoutNs = 5000000LL;

static int64_t now_ns() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

VescTransport::VescTransport() {
  for (auto& t : last_update_ns_) t.store(0);
  last_cmd_ns_.store(0);
}

VescTransport::~VescTransport() {
  close();
}

bool VescTransport::open(const Config& cfg) {
  cfg_ = cfg;

  fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ < 0) {
    fprintf(stderr, "[VescTransport] socket: %s\n", strerror(errno));
    return false;
  }

  struct ifreq ifr {};
  std::strncpy(ifr.ifr_name, cfg_.interface.c_str(), IFNAMSIZ - 1);
  struct sockaddr_can addr {};
  addr.can_family = AF_CAN;
  const bool found = ioctl(fd_, SIOCGIFINDEX, &ifr) == 0;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (!found || bind(fd_, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
    fprintf(stderr, "[VescTransport] Failed to open %s: %s (is it up at 1 Mbit/s?)\n",
            cfg_.interface.c_str(), strerror(errno));
    ::close(fd_);
    fd_ = -1;
    return false;
  }

  // Only frames addressed to us (extended id, low byte == kHostId). This
  // drops the VESCs' periodic status broadcasts, which would otherwise wake
  // the RX thread ~1500 times a second for nothing.
  struct can_filter filter;
  filter.can_id = kHostId | CAN_EFF_FLAG;
  filter.can_mask = 0xFF | CAN_EFF_FLAG | CAN_RTR_FLAG;
  setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter));

  last_cmd_ns_.store(now_ns());
  running_.store(true);
  rx_thread_ = std::thread(&VescTransport::rx_thread_fn, this);
  return true;
}

void VescTransport::close() {
  if (running_.load()) {
    running_.store(false);
    if (rx_thread_.joinable()) rx_thread_.join();
  }
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool VescTransport::is_open() const {
  return fd_ >= 0 && running_.load();
}

void VescTransport::set_rpm(size_t vesc_index, int32_t erpm) {
  if (vesc_index >= 3) return;
  last_cmd_ns_.store(now_ns());
  send_rpm(vesc_index, erpm);
}

vesc::Values VescTransport::latest(size_t vesc_index) const {
  std::lock_guard<std::mutex> lock(values_mutex_);
  return cached_values_[vesc_index < 3 ? vesc_index : 0];
}

int64_t VescTransport::last_update_ns(size_t vesc_index) const {
  return last_update_ns_[vesc_index < 3 ? vesc_index : 0].load();
}

void VescTransport::send_frame(vesc::CanId cmd, uint8_t dest, const uint8_t* data,
                               uint8_t len) {
  struct can_frame f {};
  f.can_id = (static_cast<uint32_t>(cmd) << 8 | dest) | CAN_EFF_FLAG;
  f.can_dlc = len;
  std::memcpy(f.data, data, len);

  std::lock_guard<std::mutex> lock(tx_mutex_);
  if (write(fd_, &f, sizeof(f)) == static_cast<ssize_t>(sizeof(f))) {
    if (tx_error_logged_) fprintf(stderr, "[VescTransport] CAN transmit recovered\n");
    tx_error_logged_ = false;
  } else if (!tx_error_logged_) {
    // Typically ENOBUFS: nothing acks our frames (bus unplugged or down), so
    // the TX queue fills. Logged once per outage, not once per frame.
    fprintf(stderr, "[VescTransport] CAN transmit failed: %s\n", strerror(errno));
    tx_error_logged_ = true;
  }
}

void VescTransport::send_rpm(size_t vesc_index, int32_t erpm) {
  const uint32_t v = static_cast<uint32_t>(erpm);
  const uint8_t d[4] = {static_cast<uint8_t>(v >> 24), static_cast<uint8_t>(v >> 16),
                        static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)};
  send_frame(vesc::CanId::SET_RPM, cfg_.can_ids[vesc_index], d, 4);
}

void VescTransport::request_telemetry(size_t vesc_index) {
  // [reply-to id][send mode 0: process and reply][COMM payload]
  const auto payload = vesc::make_get_values_selective();
  uint8_t d[8] = {kHostId, 0};
  std::copy(payload.begin(), payload.end(), d + 2);
  send_frame(vesc::CanId::PROCESS_SHORT_BUFFER, cfg_.can_ids[vesc_index], d,
             static_cast<uint8_t>(2 + payload.size()));
}

void VescTransport::rx_thread_fn() {
  const int64_t timeout_ns = cfg_.command_timeout.count() * 1000000LL;

  vesc::CanRxBuffer rx;
  std::vector<uint8_t> payload;

  // One request in flight: replies are reassembled from several frames into
  // one buffer, and two VESCs replying at once would interleave in it. Tried
  // giving each wheel its own reply-to id to run all three in parallel: the
  // lowest id wins CAN arbitration every time, so wheel 1 took ~400 Hz and
  // starved wheels 2 and 3 to 3-90 Hz, with timeouts and corrupted replies.
  bool pending = false;
  size_t pending_wheel = 0;
  int64_t sent_ns = 0;
  size_t next_wheel = 0;

  while (running_.load()) {
    // Wait for a frame, but never past the pending request's deadline, so
    // the timeout below fires on time. Capped at 10 ms so the command
    // watchdog still gets checked regularly.
    int wait_ms = 10;
    if (pending) {
      const int64_t left_ns = sent_ns + kTelemTimeoutNs - now_ns();
      wait_ms = static_cast<int>(std::clamp<int64_t>((left_ns + 999999) / 1000000, 0, 10));
    }
    struct pollfd pfd = {fd_, POLLIN, 0};
    if (::poll(&pfd, 1, wait_ms) > 0) {
      struct can_frame f;
      if ((pfd.revents & POLLIN) && read(fd_, &f, sizeof(f)) == sizeof(f)) {
        uint8_t sender = 0;
        vesc::Values vals;
        const auto cmd = static_cast<vesc::CanId>((f.can_id & CAN_EFF_MASK) >> 8);
        if (rx.feed(cmd, f.data, f.can_dlc, payload, sender) &&
            vesc::parse_get_values_selective(payload, vals)) {
          const int64_t rx_ns = now_ns();
          for (size_t k = 0; k < 3; ++k) {
            if (cfg_.can_ids[k] != sender) continue;
            {
              std::lock_guard<std::mutex> lock(values_mutex_);
              cached_values_[k] = vals;
            }
            last_update_ns_[k].store(rx_ns);
            if (pending && pending_wheel == k) pending = false;
          }
        }
      } else if (!(pfd.revents & POLLIN)) {
        // POLLERR: the interface went down. poll() would return
        // immediately forever, so back off instead of spinning a core.
        usleep(10000);
      }
    }

    const int64_t now = now_ns();

    // Watchdog
    const int64_t last_cmd = last_cmd_ns_.load();
    if (last_cmd > 0 && (now - last_cmd) > timeout_ns) {
      fprintf(stderr, "[VescTransport] Command timeout - sending zero RPM to all VESCs\n");
      for (size_t i = 0; i < 3; ++i) send_rpm(i, 0);
      last_cmd_ns_.store(now);
    }

    // A dead or slow VESC must not stall the round-robin for the other two.
    if (pending && (now - sent_ns) > kTelemTimeoutNs) pending = false;

    if (!pending) {
      request_telemetry(next_wheel);
      pending = true;
      pending_wheel = next_wheel;
      sent_ns = now;
      next_wheel = (next_wheel + 1) % 3;
    }
  }
}

}  // namespace robochief_ros2_control
