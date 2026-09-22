#include "robochief_ros2_control/crazyflie_imu_hardware.hpp"

#include <cstring>

#include "pluginlib/class_list_macros.hpp"
#include "zmq.h"

namespace robochief_ros2_control {

namespace {
std::string param_or(const hardware_interface::HardwareInfo& info,
                     const std::string& key, const std::string& def) {
  auto it = info.hardware_parameters.find(key);
  return it != info.hardware_parameters.end() ? it->second : def;
}
}  // namespace

hardware_interface::CallbackReturn CrazyflieImuHardware::on_init(
  const hardware_interface::HardwareInfo& info) {
  if (SensorInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  bridge_host_ = param_or(info_, "bridge_host", bridge_host_);
  zmq_port_    = static_cast<uint16_t>(std::stoi(param_or(info_, "zmq_port", "5560")));

  RCLCPP_INFO(logger_, "crazyflie-imu: expecting scripts/crazyflie_imu_bridge.py on %s:%u",
              bridge_host_.c_str(), zmq_port_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn CrazyflieImuHardware::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  zmq_context_ = zmq_ctx_new();
  if (!zmq_context_) {
    RCLCPP_FATAL(logger_, "failed to create ZMQ context");
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    sub_ = std::make_unique<robochief_zeromq_bridge_cpp_lib::Subscriber>(
      zmq_context_, bridge_host_, zmq_port_,
      std::bind(&CrazyflieImuHardware::on_sample, this, std::placeholders::_1),
      "", false);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(logger_, "failed to open ZMQ subscriber: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

void CrazyflieImuHardware::on_sample(const std::string& raw) {
  if (raw.size() != sizeof(double) * 7) {
    RCLCPP_WARN(logger_, "crazyflie-imu: got %zu bytes, expected 56 (7 doubles) -- "
               "bridge script version mismatch?", raw.size());
    return;
  }
  std::array<double, 7> sample;
  std::memcpy(sample.data(), raw.data(), raw.size());
  std::lock_guard<std::mutex> lk(sample_mtx_);
  latest_sample_ = sample;
  have_sample_ = true;
}

std::vector<hardware_interface::StateInterface>
CrazyflieImuHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> s;
  s.emplace_back("imu", "linear_acceleration.x", &imu_accel_[0]);
  s.emplace_back("imu", "linear_acceleration.y", &imu_accel_[1]);
  s.emplace_back("imu", "linear_acceleration.z", &imu_accel_[2]);
  s.emplace_back("imu", "angular_velocity.x", &imu_gyro_[0]);
  s.emplace_back("imu", "angular_velocity.y", &imu_gyro_[1]);
  s.emplace_back("imu", "angular_velocity.z", &imu_gyro_[2]);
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
