// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include "robochief_ros2_control/vesc_serial_transport.hpp"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>

namespace robochief_ros2_control {

static int64_t now_ns() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

VescSerialTransport::VescSerialTransport() {
  for (auto& c : rx_counts_) c.store(0);
  for (auto& t : last_update_ns_) t.store(0);
  last_cmd_ns_.store(0);
}

VescSerialTransport::~VescSerialTransport() {
  close();
}

bool VescSerialTransport::open(const Config& cfg) {
  cfg_ = cfg;

  fd_ = ::open(cfg_.device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    fprintf(stderr, "[VescSerialTransport] Failed to open %s: %s\n",
            cfg_.device.c_str(), strerror(errno));
    return false;
  }

  // Set to blocking mode
  int flags = fcntl(fd_, F_GETFL, 0);
  fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);

  struct termios tty;
  if (tcgetattr(fd_, &tty) != 0) {
    fprintf(stderr, "[VescSerialTransport] tcgetattr failed: %s\n", strerror(errno));
    ::close(fd_);
    fd_ = -1;
    return false;
  }

  cfmakeraw(&tty);
  cfsetispeed(&tty, B115200);
  cfsetospeed(&tty, B115200);
  // read() never waits: the RX thread waits in poll() instead, with a
  // deadline tied to the pending request. VTIME cannot do that -- its unit is
  // 0.1 s, and while read() sat in it the telemetry timeout could not fire.
  tty.c_cc[VMIN]  = 0;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    fprintf(stderr, "[VescSerialTransport] tcsetattr failed: %s\n", strerror(errno));
    ::close(fd_);
    fd_ = -1;
    return false;
  }

  last_cmd_ns_.store(now_ns());
  running_.store(true);
  rx_thread_ = std::thread(&VescSerialTransport::rx_thread_fn, this);
  return true;
}

void VescSerialTransport::close() {
  if (running_.load()) {
    running_.store(false);
    if (rx_thread_.joinable()) rx_thread_.join();
  }
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool VescSerialTransport::is_open() const {
  return fd_ >= 0 && running_.load();
}

void VescSerialTransport::set_rpm(size_t vesc_index, int32_t erpm) {
  if (vesc_index >= 3) return;
  last_cmd_ns_.store(now_ns());

  auto rpm_payload = vesc::make_set_rpm(erpm);
  std::vector<uint8_t> wire;
  if (vesc_index == 0) {
    wire = vesc::frame(rpm_payload);
  } else {
    wire = vesc::frame(
        vesc::wrap_forward_can(cfg_.can_ids[vesc_index], rpm_payload));
  }
  send_bytes(wire);
}

vesc::Values VescSerialTransport::latest(size_t vesc_index) const {
  std::lock_guard<std::mutex> lock(values_mutex_);
  return cached_values_[vesc_index < 3 ? vesc_index : 0];
}

uint64_t VescSerialTransport::rx_count(size_t vesc_index) const {
  return rx_counts_[vesc_index < 3 ? vesc_index : 0].load();
}

int64_t VescSerialTransport::last_update_ns(size_t vesc_index) const {
  return last_update_ns_[vesc_index < 3 ? vesc_index : 0].load();
}

void VescSerialTransport::send_bytes(const std::vector<uint8_t>& bytes) {
  std::lock_guard<std::mutex> lock(tx_mutex_);
  size_t written = 0;
  while (written < bytes.size()) {
    ssize_t n = write(fd_, bytes.data() + written, bytes.size() - written);
    if (n < 0) {
      if (errno == EINTR) continue;
      fprintf(stderr, "[VescSerialTransport] write error: %s\n", strerror(errno));
      break;
    }
    written += static_cast<size_t>(n);
  }
}

void VescSerialTransport::request_telemetry(size_t vesc_index) {
  auto gv = vesc::make_get_values();
  std::vector<uint8_t> wire;
  if (vesc_index == 0) {
    wire = vesc::frame(gv);
  } else {
    wire = vesc::frame(vesc::wrap_forward_can(cfg_.can_ids[vesc_index], gv));
  }
  send_bytes(wire);
}

void VescSerialTransport::send_zero_all() {
  for (size_t i = 0; i < 3; ++i) {
    auto payload = vesc::make_set_rpm(0);
    std::vector<uint8_t> wire;
    if (i == 0) {
      wire = vesc::frame(payload);
    } else {
      wire = vesc::frame(vesc::wrap_forward_can(cfg_.can_ids[i], payload));
    }
    send_bytes(wire);
  }
}

void VescSerialTransport::rx_thread_fn() {
  std::vector<uint8_t> rx_buf;
  rx_buf.reserve(1024);

  uint8_t read_buf[256];

  int64_t timeout_ns = cfg_.command_timeout.count() * 1000000LL;
  // A GET_VALUES request is abandoned if its reply has not arrived within
  // this long, and the round-robin moves on. Since replies are attributed by
  // controller_id (below), abandoning one that is merely slow no longer
  // misattributes it -- it is still credited to the right wheel when it
  // lands -- so this is purely how long a DEAD wheel may hold up the other
  // two. 20 ms is ~4x the worst healthy round trip measured with one request
  // in flight (~5.4 ms), so healthy replies are never abandoned.
  constexpr int64_t kTelemTimeoutNs = 20000000LL;
  // Requests in flight at once. One: the reply to read next always belongs
  // to the only outstanding request, so attribution cannot desync.
  //
  // Why not pipeline (this was 2, with a 5 ms timeout). Measured on the robot,
  // 2026-09-28, from vesc/telemetry_stamp_N in the running stack:
  //   2 in flight, 5 ms timeout :  17-29 Hz/wheel, ~150 gaps per 20 s, nearly
  //                                all exactly ~100 ms, worst 324 ms
  //   2 in flight, 50 ms timeout: 190 Hz/wheel, 0 gaps > 20 ms
  //   1 in flight, 5 ms timeout : 190 Hz/wheel, 0 gaps > 20 ms
  //   1 in flight, 50 ms timeout: 190 Hz/wheel, 0 gaps > 20 ms
  //   1 in flight, 20 ms timeout, poll() wait, controller_id attribution
  //   (this):                      190 Hz/wheel healthy, 0 gaps > 20 ms;
  //                                with wheel 3 pointed at an unused CAN id
  //                                (a dead VESC), wheels 1+2 hold 43.8 Hz,
  //                                where the VTIME read left them at 9.7 Hz
  // With 2 in flight a CAN-forwarded reply round-trips in ~5.2 ms median, so
  // the 5 ms timeout abandoned about half of them while they were still
  // arriving; each late reply was then credited to the next request, the
  // pending queue desynced, and the thread ended up waiting on a reply that
  // was never coming -- inside a read() that VTIME lets block for 100 ms,
  // before the timeout check below ever runs. Pipelining also bought nothing
  // when it worked: the per-wheel cost is serialized inside the master VESC's
  // CAN forwarding (USB-direct ~0.5 ms, CAN-forwarded ~2.7 ms round trip), not
  // in our request scheduling.
  //
  // The VESC itself is not the problem: a standalone test interleaving
  // SET_RPM x3 at 200 Hz with the GET_VALUES round-robin lost 0 replies.
  // An earlier note here described CAN telemetry going dead for ~1 s after
  // hammering the USB-direct wheel; that did not reproduce when the
  // port was reopened between runs, so it may be state carried on the open
  // fd rather than inside the VESC. Unconfirmed either way.
  constexpr size_t kMaxInFlight = 1;

  // Attribution. The GET_VALUES reply carries the sending VESC's
  // controller_id, so a reply is credited to the wheel whose CAN id matches
  // it, and retires that wheel's outstanding request wherever it sits in the
  // queue. This makes attribution independent of timing: a reply that shows
  // up after its request was abandoned still lands on the right wheel. (An
  // earlier version assumed replies carried no sender id and matched them by
  // arrival order; that is what let a late reply corrupt every attribution
  // after it.) Only a payload too short to include the id -- older firmware
  // -- falls back to arrival order. A reply from an id that is not one of our
  // three wheels is dropped rather than guessed at.
  std::deque<PendingRequest> pending;
  size_t next_wheel = 0;

  while (running_.load()) {
    // Wait for bytes, but never past the oldest request's deadline, so the
    // timeout below fires on time. Capped at 10 ms so the command watchdog
    // still gets checked regularly.
    int wait_ms = 10;
    if (!pending.empty()) {
      const int64_t left_ns = pending.front().sent_ns + kTelemTimeoutNs - now_ns();
      wait_ms = static_cast<int>(std::clamp<int64_t>((left_ns + 999999) / 1000000, 0, 10));
    }
    struct pollfd pfd = {fd_, POLLIN, 0};
    if (::poll(&pfd, 1, wait_ms) > 0) {
      if (pfd.revents & POLLIN) {
        ssize_t n = read(fd_, read_buf, sizeof(read_buf));
        if (n > 0) {
          rx_buf.insert(rx_buf.end(), read_buf, read_buf + n);
        }
      } else {
        // POLLERR/POLLHUP: the device went away. poll() would return
        // immediately forever, so back off instead of spinning a core.
        usleep(10000);
      }
    }

    // Parse complete frames
    auto payloads = vesc::defragment(rx_buf);
    for (auto& payload : payloads) {
      if (payload.empty()) continue;
      vesc::Values vals;
      if (!vesc::parse_get_values(payload, vals)) continue;

      int wheel_i = -1;
      if (vals.controller_id >= 0) {
        for (size_t k = 0; k < 3; ++k) {
          if (cfg_.can_ids[k] == vals.controller_id) wheel_i = static_cast<int>(k);
        }
        if (wheel_i < 0) continue;  // not one of ours
      } else if (!pending.empty()) {
        wheel_i = static_cast<int>(pending.front().wheel);  // legacy fallback
      } else {
        continue;
      }
      const size_t wheel = static_cast<size_t>(wheel_i);
      for (auto it = pending.begin(); it != pending.end(); ++it) {
        if (it->wheel == wheel) { pending.erase(it); break; }
      }
      const int64_t rx_ns = now_ns();
      {
        std::lock_guard<std::mutex> lock(values_mutex_);
        cached_values_[wheel] = vals;
      }
      rx_counts_[wheel].fetch_add(1);
      last_update_ns_[wheel].store(rx_ns);
    }

    int64_t now = now_ns();

    // Watchdog
    int64_t last_cmd = last_cmd_ns_.load();
    if (last_cmd > 0 && (now - last_cmd) > timeout_ns) {
      fprintf(stderr, "[VescSerialTransport] Command timeout - sending zero RPM to all VESCs\n");
      send_zero_all();
      last_cmd_ns_.store(now);
    }

    // Drop the oldest in-flight request if its reply never showed -- a dead
    // or slow VESC must not stall the round-robin for the other two.
    if (!pending.empty() && (now - pending.front().sent_ns) > kTelemTimeoutNs) {
      pending.pop_front();
    }

    // Keep the pipe full: top up to kMaxInFlight rather than waiting for the
    // last reply before sending the next request.
    while (pending.size() < kMaxInFlight) {
      request_telemetry(next_wheel);
      pending.push_back({next_wheel, now});
      next_wheel = (next_wheel + 1) % 3;
    }
  }
}

}  // namespace robochief_ros2_control
