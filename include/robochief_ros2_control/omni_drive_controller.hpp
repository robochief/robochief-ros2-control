// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.h"
#include "realtime_tools/realtime_publisher.h"
#include "tf2_ros/transform_broadcaster.h"

#include "robochief_ros2_control/odometry.hpp"
#include "robochief_ros2_control/omni_kinematics.hpp"
#include "robochief_ros2_control/velocity_controller.hpp"

namespace robochief_ros2_control {

class OmniDriveController : public controller_interface::ControllerInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(OmniDriveController)

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_init() override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  // Applies pid_vx_/pid_vy_/pid_vyaw_/i_clamp_/yaw_deadband_ to velocity_controller_.
  // Called at configure time and from on_set_parameters -- caller holds tunable_mutex_.
  void apply_pid_gains();
  rcl_interfaces::msg::SetParametersResult on_set_parameters(
    const std::vector<rclcpp::Parameter>& parameters);

  struct TwistCmd {
    double linear_x{0};
    double linear_y{0};
    double angular_z{0};
    rclcpp::Time stamp{0, 0, RCL_CLOCK_UNINITIALIZED};
  };

  std::vector<std::string> wheel_joint_names_;
  double wheel_radius_{0.0485};
  double base_radius_{0.165};
  std::array<double, 3> wheel_angles_deg_{0.0, 120.0, 240.0};
  double cmd_vel_timeout_{0.5};
  bool use_stamped_vel_{false};
  bool publish_odom_{true};
  bool publish_tf_{true};
  std::string odom_frame_id_{"odom"};
  std::string base_frame_id_{"base_link"};
  std::array<double, 6> twist_covariance_diagonal_{0.001, 0.001, 0.0, 0.0, 0.0, 0.01};
  std::array<double, 6> pose_covariance_diagonal_{0.001, 0.001, 0.0, 0.0, 0.0, 0.01};

  OmniGeometry geometry_;
  Odometry odometry_;

  // Acceleration limit on the incoming command (m/s^2 for translation as a
  // vector, rad/s^2 for yaw; <= 0 = off). Teleop sends velocity steps, and a
  // step asks the wheels for more torque than traction allows: the wheels
  // slip and the robot yaws faster than the yaw loop can correct. Live-
  // settable (atomics, read by the RT thread). ramped_cmd_ is the limited
  // command from the previous tick (RT thread only).
  std::atomic<double> max_linear_accel_{0.0};
  std::atomic<double> max_angular_accel_{0.0};
  Twist2D ramped_cmd_{};

  // Closed-loop yaw. When closed_loop_yaw_ is on, the yaw axis is driven by
  // PID against the IMU gyro-z reported by the hardware (whichever hardware
  // component exports "imu/angular_velocity.z" -- this code doesn't know or
  // care that it's currently CrazyflieImuHardware); translation stays
  // open-loop (vx/vy gains default 0). No feedforward yet (no slip_feedforward
  // / budget_wheels on this branch) -- deliberately deferred, see the
  // open-loop-translation branch for that half once this closes the loop.
  //
  // Dynamic reconfigure: gyro_z_sign, yaw_filter_hz, i_clamp, yaw_deadband,
  // i_leak_tau, imu_timeout, pid_vx/vy/vyaw are live-settable via `ros2 param set` while active -- see
  // on_set_parameters. closed_loop_yaw itself is NOT live: whether the IMU
  // state interface got claimed at all was decided once, at configure time,
  // by state_interface_configuration(); a live flip to true when it wasn't
  // originally requested can't retroactively claim an interface that was
  // never exported. Use the reload sequence (inactive -> unconfigured ->
  // inactive -> active) to actually change it.
  VelocityController velocity_controller_;
  bool closed_loop_yaw_{false};
  bool imu_gyro_z_bound_{false};   // set in on_activate if both IMU interfaces are present
  int imu_gyro_idx_{-1};           // positions in state_interfaces_, found by name
  int imu_stamp_idx_{-1};
  // Previous tick's freshness verdict (RT thread only); changes are logged.
  bool imu_fresh_{true};
  double gyro_z_sign_{1.0};        // flip if the IMU yaw sign is inverted
  // Smooths the gyro-z reading before it becomes the yaw PID's measurement --
  // cuts sensor noise / mechanical micro-vibration a raw derivative would
  // otherwise amplify. Off (yaw_filter_hz <= 0) by default.
  LowPassFilter1p yaw_measurement_filter_;

  // Guards everything on_set_parameters can touch (above) against a concurrent
  // read from update()'s RT thread. Held only for the brief copy-in/copy-out,
  // never across the whole update() cycle.
  std::mutex tunable_mutex_;
  double i_clamp_{0.0};
  double yaw_deadband_{0.0};
  double i_leak_tau_{0.0};
  // Max age of an IMU sample (by imu/stamp) the yaw loop will act on; older
  // and the loop drops to feedforward until fresh samples return. 10 ms is
  // ~3x the worst age measured on a healthy 500 Hz stream.
  double imu_timeout_{0.01};
  std::vector<double> pid_vx_gains_{0.0, 0.0, 0.0};
  std::vector<double> pid_vy_gains_{0.0, 0.0, 0.0};
  std::vector<double> pid_vyaw_gains_{0.0, 0.0, 0.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_params_handle_;

  realtime_tools::RealtimeBuffer<TwistCmd> rt_cmd_vel_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_twist_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_twist_stamped_;

  std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>> rt_odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Pre-allocated odom message to avoid RT allocation
  nav_msgs::msg::Odometry odom_msg_;

  // Debug: the body twist right after the PID, on "~/controlled_cmd". Lets a
  // bag/echo compare the controller's own output against the final per-wheel
  // commands in /joint_states -- this is exactly what let us trace where yaw
  // chatter entered the pipeline.
  std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistStamped>>
    rt_debug_controlled_pub_;
};

}  // namespace robochief_ros2_control
