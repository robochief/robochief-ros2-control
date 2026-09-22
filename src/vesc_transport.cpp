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
  // One GET_VALUES reply times out if not received within 5 ms.
  constexpr int64_t kTelemTimeoutNs = 5000000LL;
  // Requests in flight at once. The single UART is the real bottleneck (one
  // GET_VALUES reply is ~59 bytes, ~5.1 ms to receive at 115200 baud) --
  // keeping only 1 request "ahead" is enough to keep that RX pipe saturated
  // (a ~0.6 ms request TX finishes long before the prior ~5.1 ms reply RX
  // does), so this replaces the old wait-for-reply-then-send-next sequencing
  // with continuous round-robin streaming. Net effect: each wheel's telemetry
  // now refreshes roughly every ~3 x reply-RX-time (~15 ms, ~65 Hz) instead of
  // every ~3 x full-round-trip (~20-24 ms, ~45 Hz) -- still short of the
  // 100 Hz control/cmd rate, which this single serial link's byte budget
  // cannot reach without a higher baud rate or a lighter-than-GET_VALUES
  // query; this closes the gap as far as pipelining alone can.
  constexpr size_t kMaxInFlight = 2;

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
