#include "robochief_ros2_control/crazyflie_imu_hardware.hpp"

#include <libusb.h>
#include <pthread.h>
#include <sched.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "robochief_ros2_control/crtp.hpp"
#include "robochief_ros2_control/drive_heartbeat.hpp"

namespace robochief_ros2_control {

namespace {

using Clock = std::chrono::steady_clock;

// 0483:5740 is ST's generic VCP id: the VESC reports it too, so the Crazyflie
// is picked out by its manufacturer string, as cflib does.
constexpr uint16_t kVid = 0x0483;
constexpr uint16_t kPid = 0x5740;
constexpr char kManufacturer[] = "Bitcraze AB";
constexpr unsigned char kEpOut = 0x01;
constexpr unsigned char kEpIn = 0x81;
// Vendor request that routes CRTP over USB instead of the radio (cflib's set_crtp_to_usb).
constexpr uint8_t kReqCrtpToUsb = 0x01;

// Status bar (robochief-bolt, make ROS=1): rcbolt.ros holds it green for that many
// 10 ms ticks, so it is refreshed while the drive controller runs and lapses to red.
constexpr double kLedPeriodS = 0.2;
constexpr double kDriveTimeoutS = 0.5;
constexpr uint8_t kLedHoldTicks = 100;

constexpr uint8_t kBlockId = 1;
constexpr double kG = 9.80665;
constexpr double kDegToRad = M_PI / 180.0;
// The six variables, in the order they are packed into the log block.
constexpr const char* kVars[6][2] = {
  {"acc", "x"}, {"acc", "y"}, {"acc", "z"}, {"gyro", "x"}, {"gyro", "y"}, {"gyro", "z"}};

std::string param_or(const hardware_interface::HardwareInfo& info,
                     const std::string& key, const std::string& def) {
  auto it = info.hardware_parameters.find(key);
  return it != info.hardware_parameters.end() ? it->second : def;
}

double now_monotonic() {
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

}  // namespace

CrazyflieImuHardware::~CrazyflieImuHardware() { stop_thread(); }

hardware_interface::CallbackReturn CrazyflieImuHardware::on_init(
  const hardware_interface::HardwareInfo& info) {
  if (SensorInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  log_period_ms_ = std::stoi(param_or(info_, "log_period_ms", "2"));
  rx_thread_priority_ = std::stoi(param_or(info_, "rx_thread_priority", "55"));
  if (log_period_ms_ < 1 || log_period_ms_ > 65535) {
    RCLCPP_FATAL(logger_, "log_period_ms must be 1..65535, got %d", log_period_ms_);
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn CrazyflieImuHardware::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  if (libusb_init(&usb_ctx_) != 0) {
    RCLCPP_FATAL(logger_, "libusb_init failed");
    usb_ctx_ = nullptr;
    return hardware_interface::CallbackReturn::ERROR;
  }
  // Connecting happens in the thread, with retries, so a missing or slow
  // Crazyflie never blocks bringup. Until it streams, imu/stamp stays 0 and
  // OmniDriveController keeps closed-loop yaw suspended.
  running_ = true;
  rx_thread_ = std::thread(&CrazyflieImuHardware::rx_thread_fn, this);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn CrazyflieImuHardware::on_cleanup(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  stop_thread();
  return hardware_interface::CallbackReturn::SUCCESS;
}

void CrazyflieImuHardware::stop_thread() {
  running_ = false;
  if (rx_thread_.joinable()) rx_thread_.join();
  if (usb_ctx_) {
    libusb_exit(usb_ctx_);
    usb_ctx_ = nullptr;
  }
}

// ---- USB ------------------------------------------------------------------

libusb_device_handle* CrazyflieImuHardware::open_crazyflie() {
  libusb_device** list = nullptr;
  const ssize_t n = libusb_get_device_list(usb_ctx_, &list);
  libusb_device_handle* found = nullptr;
  for (ssize_t i = 0; i < n && !found; ++i) {
    libusb_device_descriptor d{};
    if (libusb_get_device_descriptor(list[i], &d) != 0) continue;
    if (d.idVendor != kVid || d.idProduct != kPid || d.iManufacturer == 0) continue;
    libusb_device_handle* h = nullptr;
    if (libusb_open(list[i], &h) != 0) continue;  // e.g. the VESC's node without permission
    unsigned char s[64] = {0};
    const int len = libusb_get_string_descriptor_ascii(h, d.iManufacturer, s, sizeof(s));
    if (len > 0 && std::string(reinterpret_cast<char*>(s), len) == kManufacturer) {
      found = h;
    } else {
      libusb_close(h);
    }
  }
  libusb_free_device_list(list, 1);
  if (!found) return nullptr;

  libusb_set_auto_detach_kernel_driver(found, 1);
  int r = libusb_claim_interface(found, 0);
  if (r != 0) {
    // Not configured yet (nothing bound the composite VCP): configure, then claim.
    libusb_set_configuration(found, 1);
    r = libusb_claim_interface(found, 0);
  }
  if (r != 0) {
    RCLCPP_WARN(logger_, "found the Crazyflie but could not claim interface 0: %s",
                libusb_error_name(r));
    libusb_close(found);
    return nullptr;
  }
  r = libusb_control_transfer(found, LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE |
                              LIBUSB_ENDPOINT_OUT, kReqCrtpToUsb, 1, 1, nullptr, 0, 1000);
  if (r < 0) {
    RCLCPP_WARN(logger_, "could not switch the Crazyflie to CRTP-over-USB: %s",
                libusb_error_name(r));
    libusb_release_interface(found, 0);
    libusb_close(found);
    return nullptr;
  }
  return found;
}

void CrazyflieImuHardware::close_crazyflie(libusb_device_handle* h) {
  if (!h) return;
  send(h, crtp::make_reset());  // stop the stream; best effort
  libusb_control_transfer(h, LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE |
                          LIBUSB_ENDPOINT_OUT, kReqCrtpToUsb, 1, 0, nullptr, 0, 200);
  libusb_release_interface(h, 0);
  libusb_close(h);
}

bool CrazyflieImuHardware::send(libusb_device_handle* h, const std::vector<uint8_t>& pkt) {
  int done = 0;
  const int r = libusb_bulk_transfer(h, kEpOut, const_cast<uint8_t*>(pkt.data()),
                                     static_cast<int>(pkt.size()), &done, 50);
  return r == 0 && done == static_cast<int>(pkt.size());
}

/// >0: bytes received; 0: nothing within timeout_ms; <0: the link is gone.
int CrazyflieImuHardware::recv(libusb_device_handle* h, uint8_t* buf, int timeout_ms) {
  int got = 0;
  const int r = libusb_bulk_transfer(h, kEpIn, buf, 64, &got, timeout_ms);
  if (r == LIBUSB_ERROR_TIMEOUT) return 0;
  return r == 0 ? got : -1;
}

template <typename Match>
bool CrazyflieImuHardware::request(libusb_device_handle* h, const std::vector<uint8_t>& pkt,
                                   Match match, int timeout_ms, int attempts) {
  uint8_t buf[64];
  for (int a = 0; a < attempts && running_; ++a) {
    if (!send(h, pkt)) return false;
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (Clock::now() < deadline) {
      const int n = recv(h, buf, 20);
      if (n < 0) return false;
      // Anything else that arrives meanwhile (console text, ...) is skipped.
      if (n > 0 && match(buf, static_cast<size_t>(n))) return true;
    }
  }
  return false;
}

bool CrazyflieImuHardware::start_logging(libusb_device_handle* h) {
  uint8_t buf[64];
  for (int i = 0; i < 100 && recv(h, buf, 5) > 0; ++i) {}  // drain a previous session

  // Blocks survive a USB reconnect on the Crazyflie side, so clear them first.
  uint8_t ret = 0;
  if (!request(h, crtp::make_reset(), [&](const uint8_t* p, size_t n) {
        return crtp::parse_control_reply(p, n, crtp::kCtrlReset, ret); })) {
    RCLCPP_WARN(logger_, "no reply to the log reset");
    return false;
  }

  crtp::TocInfo info;
  if (!request(h, crtp::make_toc_info_v2(), [&](const uint8_t* p, size_t n) {
        return crtp::parse_toc_info_v2(p, n, info); })) {
    RCLCPP_WARN(logger_, "no reply to the log TOC info request");
    return false;
  }

  // Variable ids depend on the firmware build, so look them up by name.
  std::array<int, 6> ids;
  ids.fill(-1);
  int matched = 0;
  for (uint32_t id = 0; id < info.count && matched < 6 && running_; ++id) {
    crtp::TocItem item;
    if (!request(h, crtp::make_toc_item_v2(static_cast<uint16_t>(id)),
                 [&](const uint8_t* p, size_t n) {
                   return crtp::parse_toc_item_v2(p, n, item) && item.id == id; })) {
      RCLCPP_WARN(logger_, "no reply for log TOC item %u of %u", id,
                  static_cast<unsigned>(info.count));
      return false;
    }
    for (int v = 0; v < 6; ++v) {
      if (ids[v] < 0 && item.group == kVars[v][0] && item.name == kVars[v][1]) {
        ids[v] = item.id;
        ++matched;
      }
    }
  }
  if (matched < 6) {
    RCLCPP_ERROR(logger_, "log TOC (%u entries) lacks some of acc.x/y/z, gyro.x/y/z",
                 static_cast<unsigned>(info.count));
    return false;
  }

  const auto create = crtp::make_create_block_v2(
    kBlockId, std::vector<uint16_t>(ids.begin(), ids.end()));
  if (create.empty()) {
    RCLCPP_ERROR(logger_, "a variable has TOC id 255, which the firmware's V2 block "
                 "creation reads as a memory address; cannot log it");
    return false;
  }
  if (!request(h, create, [&](const uint8_t* p, size_t n) {
        return crtp::parse_control_reply(p, n, crtp::kCtrlCreateBlockV2, ret); }) || ret != 0) {
    RCLCPP_WARN(logger_, "creating the log block failed (ret %u)", static_cast<unsigned>(ret));
    return false;
  }
  if (!request(h, crtp::make_start_block_v2(kBlockId, static_cast<uint16_t>(log_period_ms_)),
               [&](const uint8_t* p, size_t n) {
                 return crtp::parse_control_reply(p, n, crtp::kCtrlStartBlockV2, ret); }) ||
      ret != 0) {
    RCLCPP_WARN(logger_, "starting the log block failed (ret %u)", static_cast<unsigned>(ret));
    return false;
  }
  return true;
}

void CrazyflieImuHardware::rx_thread_fn() {
  if (rx_thread_priority_ > 0) {
    sched_param sp{};
    sp.sched_priority = rx_thread_priority_;
    const int e = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (e != 0) {
      RCLCPP_WARN(logger_, "could not give the IMU reader SCHED_FIFO %d (%s); it runs on the "
                  "normal scheduler", rx_thread_priority_, std::strerror(e));
    }
  }

  // Sleep in short steps so shutdown is never held up.
  auto nap = [this](int ms) {
    for (int t = 0; t < ms && running_; t += 50) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  };

  bool reported_missing = false;
  while (running_) {
    libusb_device_handle* h = open_crazyflie();
    if (!h) {
      if (!reported_missing) {
        RCLCPP_WARN(logger_, "no Crazyflie on USB (%04x:%04x, \"%s\"); retrying every second",
                    kVid, kPid, kManufacturer);
        reported_missing = true;
      }
      nap(1000);
      continue;
    }
    if (!start_logging(h)) {
      close_crazyflie(h);
      nap(1000);
      continue;
    }
    reported_missing = false;
    RCLCPP_INFO(logger_, "streaming acc+gyro every %d ms", log_period_ms_);

    uint8_t buf[64];
    float v[6];
    uint32_t device_ms = 0;
    auto last_data = Clock::now();
    double last_led = 0.0;
    while (running_) {
      const int n = recv(h, buf, 100);
      const double stamp = now_monotonic();  // as close to receipt as this thread gets
      if (n < 0) {
        RCLCPP_WARN(logger_, "USB link to the Crazyflie lost; reconnecting");
        break;
      }
      if (n > 0 && crtp::parse_log_data(buf, static_cast<size_t>(n), kBlockId, 6, v,
                                         device_ms)) {
        last_data = Clock::now();
        std::lock_guard<std::mutex> lk(sample_mtx_);
        latest_sample_ = {v[0] * kG, v[1] * kG, v[2] * kG,
                          v[3] * kDegToRad, v[4] * kDegToRad, v[5] * kDegToRad, stamp};
        have_sample_ = true;
      } else if (Clock::now() - last_data > std::chrono::seconds(1)) {
        RCLCPP_WARN(logger_, "no IMU data for 1 s; reconnecting");
        break;
      }
      if (stamp - last_led > kLedPeriodS && stamp - drive_heartbeat.load() < kDriveTimeoutS) {
        last_led = stamp;
        send(h, crtp::make_set_param_u8("rcbolt", "ros", kLedHoldTicks));  // best effort
      }
    }
    close_crazyflie(h);
  }
}

// ---- ros2_control ----------------------------------------------------------

std::vector<hardware_interface::StateInterface>
CrazyflieImuHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> s;
  s.emplace_back("imu", "linear_acceleration.x", &imu_accel_[0]);
  s.emplace_back("imu", "linear_acceleration.y", &imu_accel_[1]);
  s.emplace_back("imu", "linear_acceleration.z", &imu_accel_[2]);
  s.emplace_back("imu", "angular_velocity.x", &imu_gyro_[0]);
  s.emplace_back("imu", "angular_velocity.y", &imu_gyro_[1]);
  s.emplace_back("imu", "angular_velocity.z", &imu_gyro_[2]);
  s.emplace_back("imu", "orientation.x", &imu_orientation_[0]);
  s.emplace_back("imu", "orientation.y", &imu_orientation_[1]);
  s.emplace_back("imu", "orientation.z", &imu_orientation_[2]);
  s.emplace_back("imu", "orientation.w", &imu_orientation_[3]);
  s.emplace_back("imu", "stamp", &imu_stamp_);
  return s;
}

hardware_interface::return_type CrazyflieImuHardware::read(
  const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  std::lock_guard<std::mutex> lk(sample_mtx_);
  if (have_sample_) {
    imu_accel_[0] = latest_sample_[0];
    imu_accel_[1] = latest_sample_[1];
    imu_accel_[2] = latest_sample_[2];
    imu_gyro_[0]  = latest_sample_[3];
    imu_gyro_[1]  = latest_sample_[4];
    imu_gyro_[2]  = latest_sample_[5];
    imu_stamp_    = latest_sample_[6];
  }
  return hardware_interface::return_type::OK;
}

}  // namespace robochief_ros2_control

PLUGINLIB_EXPORT_CLASS(robochief_ros2_control::CrazyflieImuHardware,
                       hardware_interface::SensorInterface)
