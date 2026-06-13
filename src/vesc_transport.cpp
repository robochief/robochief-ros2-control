#include "robochief_ros2_control/vesc_transport.hpp"

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <ctime>

namespace robochief_ros2_control {

static int64_t now_ns() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

VescTransport::VescTransport() {
  for (auto& c : rx_counts_) c.store(0);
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

  int64_t timeout_ns  = cfg_.command_timeout.count() * 1000000LL;
  // One GET_VALUES reply times out if not received within 5 ms.
  constexpr int64_t kTelemTimeoutNs = 5000000LL;
  // Minimum gap between completing one full round-robin cycle and starting next.
  int64_t cycle_period_ns = cfg_.telemetry_period.count() * 1000000LL;

  // Sequential telemetry state: send one request, wait for reply, advance.
  // VESC firmware strips FORWARD_CAN from replies so we cannot identify the
  // sender from the payload — strict sequencing is the only safe attribution.
  size_t  telem_idx     = 0;
  bool    telem_waiting = false;
  int64_t telem_sent_ns = 0;
  int64_t next_cycle_ns = now_ns();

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
      if (vesc::parse_get_values(payload, vals) && telem_waiting) {
        {
          std::lock_guard<std::mutex> lock(values_mutex_);
          cached_values_[telem_idx] = vals;
        }
        rx_counts_[telem_idx].fetch_add(1);
        telem_waiting = false;
        telem_idx = (telem_idx + 1) % 3;
        if (telem_idx == 0) next_cycle_ns = now_ns() + cycle_period_ns;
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

    // Telemetry: fire next request only when not waiting for a reply
    if (!telem_waiting && now >= next_cycle_ns) {
      request_telemetry(telem_idx);
      telem_sent_ns = now;
      telem_waiting = true;
    }

    // Advance on timeout so a dead VESC doesn't stall the other two
    if (telem_waiting && (now - telem_sent_ns) > kTelemTimeoutNs) {
      telem_waiting = false;
      telem_idx = (telem_idx + 1) % 3;
      if (telem_idx == 0) next_cycle_ns = now_ns() + cycle_period_ns;
    }
  }
}

}  // namespace robochief_ros2_control
