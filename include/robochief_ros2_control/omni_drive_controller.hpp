#pragma once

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
  double slip_gain_{0.0};
  double max_wheel_speed_{0.0};
  Twist2D prev_body_cmd_{};
  bool use_stamped_vel_{false};
  bool publish_odom_{true};
  bool publish_tf_{true};
  std::string odom_frame_id_{"odom"};
  std::string base_frame_id_{"base_link"};
  std::array<double, 6> twist_covariance_diagonal_{0.001, 0.001, 0.0, 0.0, 0.0, 0.01};
  std::array<double, 6> pose_covariance_diagonal_{0.001, 0.001, 0.0, 0.0, 0.0, 0.01};

  OmniGeometry geometry_;
  Odometry odometry_;

  // Closed-loop body-velocity control (mp1-passthrough). When closed_loop_yaw_
  // is on, the yaw axis is driven by PID against the IMU gyro-z reported by the
  // hardware; translation stays open-loop (vx/vy gains default 0). Requires the
  // hardware to export "imu/angular_velocity.z" as a state interface.
  //
  // Dynamic reconfigure (2026-09-15): gyro_z_sign, yaw_filter_hz, i_clamp,
  // yaw_deadband, pid_vx/vy/vyaw are all live-settable via `ros2 param set`
  // while active -- no reload/relaunch needed, which is the whole point given
  // how much of this session was gain search. closed_loop_yaw itself is NOT
  // live: whether the IMU state interface got claimed at all was decided once,
  // at configure time, by state_interface_configuration() -- a live flip to
  // true when it wasn't originally requested can't retroactively claim an
  // interface that was never exported. on_set_parameters rejects that one with
  // a clear reason instead of silently no-op'ing; use the reload sequence
  // (inactive -> unconfigured -> inactive -> active) to actually change it.
  VelocityController velocity_controller_;
  bool closed_loop_yaw_{false};
  bool imu_gyro_z_bound_{false};   // set in on_activate if the interface is present
  double gyro_z_sign_{1.0};        // flip if the IMU yaw sign is inverted
  // Smooths the gyro-z reading before it becomes the yaw PID's measurement --
  // cuts high-frequency chatter (sensor noise or wheel-command-quantization-
  // induced micro-vibration) that persisted even with kd=0 (2026-09-15
  // tuning). Off (yaw_filter_hz <= 0) by default.
  LowPassFilter1p yaw_measurement_filter_;

  // Guards everything on_set_parameters can touch (above) against a concurrent
  // read from update()'s RT thread. Held only for the brief copy-in/copy-out,
  // never across the whole update() cycle.
  std::mutex tunable_mutex_;
  double i_clamp_{0.0};
  double yaw_deadband_{0.0};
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

  // Debug: the body twist right after the PID (before slip_feedforward and
  // budget_wheels), on "~/controlled_cmd". Lets a bag/echo directly compare
  // the controller's own output against the final per-wheel commands in
  // /joint_states -- added 2026-09-15 to trace where yaw chatter enters the
  // pipeline (the PID, the mixer, or downstream of ROS entirely).
  std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistStamped>>
    rt_debug_controlled_pub_;
};

}  // namespace robochief_ros2_control
