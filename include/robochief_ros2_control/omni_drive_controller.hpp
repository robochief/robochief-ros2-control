#pragma once

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.h"
#include "realtime_tools/realtime_publisher.h"
#include "tf2_ros/transform_broadcaster.h"

#include "robochief_ros2_control/odometry.hpp"
#include "robochief_ros2_control/omni_kinematics.hpp"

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
  struct TwistCmd {
    double linear_x{0};
    double linear_y{0};
    double angular_z{0};
    rclcpp::Time stamp{0, 0, RCL_CLOCK_UNINITIALIZED};
  };

  std::vector<std::string> wheel_joint_names_;
  double wheel_radius_{0.0485};
  double base_radius_{0.165};
  std::array<double, 3> wheel_angles_deg_{90.0, 210.0, 330.0};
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

  realtime_tools::RealtimeBuffer<TwistCmd> rt_cmd_vel_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_twist_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_twist_stamped_;

  std::shared_ptr<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>> rt_odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Pre-allocated odom message to avoid RT allocation
  nav_msgs::msg::Odometry odom_msg_;
};

}  // namespace robochief_ros2_control
