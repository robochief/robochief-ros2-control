#include "robochief_ros2_control/vesc_transport.hpp"

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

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

VescTransport::VescTransport() {
  for (auto& c : rx_counts_) c.store(0);
  for (auto& t : last_update_ns_) t.store(0);
  last_cmd_ns_.store(0);
}

VescTransport::~VescTransport() {
  close();
}

bool VescTransport::open(const Config& cfg) {
  cfg_ = cfg;

  fd_ = ::open(cfg_.device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    fprintf(stderr, "[VescTransport] Failed to open %s: %s\n",
            cfg_.device.c_str(), strerror(errno));
    return false;
  }

  // Set to blocking mode
  int flags = fcntl(fd_, F_GETFL, 0);
  fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);

  struct termios tty;
  if (tcgetattr(fd_, &tty) != 0) {
    fprintf(stderr, "[VescTransport] tcgetattr failed: %s\n", strerror(errno));
    ::close(fd_);
    fd_ = -1;
    return false;
  }

  cfmakeraw(&tty);
  cfsetispeed(&tty, B115200);
  cfsetospeed(&tty, B115200);
  tty.c_cc[VMIN]  = 0;
  tty.c_cc[VTIME] = 1;  // 0.1 second read timeout

  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    fprintf(stderr, "[VescTransport] tcsetattr failed: %s\n", strerror(errno));
    ::close(fd_);
    fd_ = -1;
    return false;
  }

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

vesc::Values VescTransport::latest(size_t vesc_index) const {
  std::lock_guard<std::mutex> lock(values_mutex_);
  return cached_values_[vesc_index < 3 ? vesc_index : 0];
}

uint64_t VescTransport::rx_count(size_t vesc_index) const {
  return rx_counts_[vesc_index < 3 ? vesc_index : 0].load();
}

int64_t VescTransport::last_update_ns(size_t vesc_index) const {
  return last_update_ns_[vesc_index < 3 ? vesc_index : 0].load();
}

void VescTransport::send_bytes(const std::vector<uint8_t>& bytes) {
  std::lock_guard<std::mutex> lock(tx_mutex_);
  size_t written = 0;
  while (written < bytes.size()) {
    ssize_t n = write(fd_, bytes.data() + written, bytes.size() - written);
    if (n < 0) {
      if (errno == EINTR) continue;
      fprintf(stderr, "[VescTransport] write error: %s\n", strerror(errno));
      break;
    }
    written += static_cast<size_t>(n);
  }
}

void VescTransport::request_telemetry(size_t vesc_index) {
  auto gv = vesc::make_get_values();
  std::vector<uint8_t> wire;
  if (vesc_index == 0) {
    wire = vesc::frame(gv);
  } else {
    wire = vesc::frame(vesc::wrap_forward_can(cfg_.can_ids[vesc_index], gv));
  }
  send_bytes(wire);
}

void VescTransport::send_zero_all() {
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

void VescTransport::rx_thread_fn() {
  std::vector<uint8_t> rx_buf;
  rx_buf.reserve(1024);

  uint8_t read_buf[256];

  int64_t timeout_ns = cfg_.command_timeout.count() * 1000000LL;
  // A GET_VALUES request is abandoned if its reply has not arrived within
  // this long. It must sit well above the real round trip, not near it:
  // abandoning a reply that is merely slow is worse than waiting, because
  // the reply still arrives and gets credited to the NEXT request.
  constexpr int64_t kTelemTimeoutNs = 50000000LL;
  // Requests in flight at once. One: the reply to read next always belongs
  // to the only outstanding request, so attribution cannot desync.
  //
  // Why not pipeline (this was 2, with a 5 ms timeout). Measured on rc07,
  // 2026-09-28, from vesc/telemetry_stamp_N in the running stack:
  //   2 in flight, 5 ms timeout :  17-29 Hz/wheel, ~150 gaps per 20 s, nearly
  //                                all exactly ~100 ms, worst 324 ms
  //   2 in flight, 50 ms timeout: 190 Hz/wheel, 0 gaps > 20 ms
  //   1 in flight, 5 ms timeout : 190 Hz/wheel, 0 gaps > 20 ms
  //   1 in flight, 50 ms timeout: 190 Hz/wheel, 0 gaps > 20 ms  (this)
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
  // hammering the USB-direct wheel; on rc07 that did not reproduce when the
  // port was reopened between runs, so it may be state carried on the open
  // fd rather than inside the VESC. Unconfirmed either way.
  constexpr size_t kMaxInFlight = 1;

  // Replies carry no sender ID (VESC firmware strips FORWARD_CAN before
  // replying), so attribution relies on the master VESC answering
  // CAN-forwarded requests in the order it received them. pending_ is that
  // assumption made explicit: front() is always the oldest still-unanswered
  // request, and the next GET_VALUES payload to parse is assumed to be its
  // reply. Unverified beyond firmware inspection -- if a future VESC firmware
  // reorders forwarded replies, attribution silently corrupts.
  std::deque<PendingRequest> pending;
  size_t next_wheel = 0;

  while (running_.load()) {
    // Read available bytes
    ssize_t n = read(fd_, read_buf, sizeof(read_buf));
    if (n > 0) {
      rx_buf.insert(rx_buf.end(), read_buf, read_buf + n);
    }

    // Parse complete frames
    auto payloads = vesc::defragment(rx_buf);
    for (auto& payload : payloads) {
      if (payload.empty()) continue;
      vesc::Values vals;
      if (vesc::parse_get_values(payload, vals) && !pending.empty()) {
        size_t wheel = pending.front().wheel;
        pending.pop_front();
        int64_t rx_ns = now_ns();
        {
          std::lock_guard<std::mutex> lock(values_mutex_);
          cached_values_[wheel] = vals;
        }
        rx_counts_[wheel].fetch_add(1);
        last_update_ns_[wheel].store(rx_ns);
      }
    }

    int64_t now = now_ns();

    // Watchdog
    int64_t last_cmd = last_cmd_ns_.load();
    if (last_cmd > 0 && (now - last_cmd) > timeout_ns) {
      fprintf(stderr, "[VescTransport] Command timeout - sending zero RPM to all VESCs\n");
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
