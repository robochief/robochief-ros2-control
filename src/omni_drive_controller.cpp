#include "robochief_ros2_control/omni_drive_controller.hpp"

#include <cmath>
#include <string>

#include "controller_interface/helpers.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace robochief_ros2_control {

controller_interface::InterfaceConfiguration
OmniDriveController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto& name : wheel_joint_names_) {
    config.names.push_back(name + "/velocity");
  }
  return config;
}

controller_interface::InterfaceConfiguration
OmniDriveController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto& name : wheel_joint_names_) {
    config.names.push_back(name + "/velocity");
  }
  return config;
}

controller_interface::CallbackReturn OmniDriveController::on_init() {
  auto_declare<std::vector<std::string>>("wheel_joint_names", {});
  auto_declare<double>("wheel_radius", 0.05);
  auto_declare<double>("base_radius", 0.195);
  auto_declare<std::vector<double>>("wheel_angles_deg", {0.0, 120.0, 240.0});
  auto_declare<double>("cmd_vel_timeout", 0.5);
  auto_declare<bool>("use_stamped_vel", false);
  auto_declare<bool>("publish_odom", true);
  auto_declare<bool>("publish_tf", true);
  auto_declare<std::string>("odom_frame_id", std::string("odom"));
  auto_declare<std::string>("base_frame_id", std::string("base_link"));
  auto_declare<std::vector<double>>("twist_covariance_diagonal",
    std::vector<double>{0.001, 0.001, 0.0, 0.0, 0.0, 0.01});
  auto_declare<std::vector<double>>("pose_covariance_diagonal",
    std::vector<double>{0.001, 0.001, 0.0, 0.0, 0.0, 0.01});
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn OmniDriveController::on_configure(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  auto node = get_node();

  wheel_joint_names_ = node->get_parameter("wheel_joint_names").as_string_array();
  if (wheel_joint_names_.size() != 3) {
    RCLCPP_ERROR(node->get_logger(), "wheel_joint_names must have 3 elements, got %zu",
                 wheel_joint_names_.size());
    return controller_interface::CallbackReturn::ERROR;
  }

  wheel_radius_     = node->get_parameter("wheel_radius").as_double();
  base_radius_      = node->get_parameter("base_radius").as_double();
  cmd_vel_timeout_  = node->get_parameter("cmd_vel_timeout").as_double();
  use_stamped_vel_  = node->get_parameter("use_stamped_vel").as_bool();
  publish_odom_     = node->get_parameter("publish_odom").as_bool();
  publish_tf_       = node->get_parameter("publish_tf").as_bool();
  odom_frame_id_    = node->get_parameter("odom_frame_id").as_string();
  base_frame_id_    = node->get_parameter("base_frame_id").as_string();

  auto angles_deg = node->get_parameter("wheel_angles_deg").as_double_array();
  auto twist_cov  = node->get_parameter("twist_covariance_diagonal").as_double_array();
  auto pose_cov   = node->get_parameter("pose_covariance_diagonal").as_double_array();

  if (angles_deg.size() >= 3) {
    for (int i = 0; i < 3; ++i) wheel_angles_deg_[i] = angles_deg[i];
  }
  if (twist_cov.size() >= 6) {
    for (int i = 0; i < 6; ++i) twist_covariance_diagonal_[i] = twist_cov[i];
  }
  if (pose_cov.size() >= 6) {
    for (int i = 0; i < 6; ++i) pose_covariance_diagonal_[i] = pose_cov[i];
  }

  // Build geometry
  geometry_.wheel_radius = wheel_radius_;
  geometry_.base_radius  = base_radius_;
  for (int i = 0; i < 3; ++i) {
    geometry_.wheel_angles_rad[i] = wheel_angles_deg_[i] * M_PI / 180.0;
  }
  geometry_.invert.fill(false);

  // Odometry parameters
  Odometry::Params odom_params;
  odom_params.sigma_vx = twist_covariance_diagonal_[0];
  odom_params.sigma_vy = twist_covariance_diagonal_[1];
  odom_params.sigma_wz = twist_covariance_diagonal_[5];
  odometry_.setParams(odom_params);

  // Pre-fill odom message fields that don't change
  odom_msg_.header.frame_id    = odom_frame_id_;
  odom_msg_.child_frame_id     = base_frame_id_;

  // Build publishers
  if (publish_odom_) {
    // Relative names, not "/odom" — a controller's node inherits the
    // controller_manager's namespace, so "odom" resolves to /rc00/odom when
    // the manager is launched under /rc00. The leading slash pinned every
    // instance to the same global topic, which made multi-robot namespacing
    // a no-op. Single-robot setups are unaffected (empty namespace -> /odom).
    auto pub = node->create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(10));
    rt_odom_pub_ =
      std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(pub);
  }
  if (publish_tf_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node);
  }

  // Subscriber
  if (use_stamped_vel_) {
    sub_twist_stamped_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        TwistCmd cmd;
        cmd.linear_x  = msg->twist.linear.x;
        cmd.linear_y  = msg->twist.linear.y;
        cmd.angular_z = msg->twist.angular.z;
        cmd.stamp     = msg->header.stamp;
        rt_cmd_vel_.writeFromNonRT(cmd);
      });
  } else {
    sub_twist_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(10),
      [this, node](const geometry_msgs::msg::Twist::SharedPtr msg) {
        TwistCmd cmd;
        cmd.linear_x  = msg->linear.x;
        cmd.linear_y  = msg->linear.y;
        cmd.angular_z = msg->angular.z;
        cmd.stamp     = node->now();
        rt_cmd_vel_.writeFromNonRT(cmd);
      });
  }

  RCLCPP_INFO(node->get_logger(),
              "OmniDriveController configured: wheels=[%s,%s,%s] r=%.4f L=%.4f",
              wheel_joint_names_[0].c_str(), wheel_joint_names_[1].c_str(),
              wheel_joint_names_[2].c_str(), wheel_radius_, base_radius_);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn OmniDriveController::on_activate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  odometry_.reset();
  TwistCmd zero{};
  zero.stamp = get_node()->now();
  rt_cmd_vel_.writeFromNonRT(zero);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn OmniDriveController::on_deactivate(
  const rclcpp_lifecycle::State& /*previous_state*/) {
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type OmniDriveController::update(
  const rclcpp::Time& time, const rclcpp::Duration& period) {
  // 1. Get command velocity
  const TwistCmd* cmd = rt_cmd_vel_.readFromRT();
  Twist2D body_cmd{};
  if (cmd) {
    double age = (time - cmd->stamp).seconds();
    if (cmd->stamp.nanoseconds() > 0 && age <= cmd_vel_timeout_) {
      body_cmd.vx = cmd->linear_x;
      body_cmd.vy = cmd->linear_y;
      body_cmd.wz = cmd->angular_z;
    }
  }

  // 2. Compute wheel commands and write
  auto wheel_cmds = inverse_kinematics(geometry_, body_cmd);
  for (size_t i = 0; i < 3 && i < command_interfaces_.size(); ++i) {
    command_interfaces_[i].set_value(wheel_cmds[i]);
  }

  // 3. Read wheel states for odometry
  std::array<double, 3> wheel_vels{};
  for (size_t i = 0; i < 3 && i < state_interfaces_.size(); ++i) {
    wheel_vels[i] = state_interfaces_[i].get_value();
  }
  Twist2D measured = forward_kinematics(geometry_, wheel_vels);

  // 4. Integrate odometry
  double dt = period.seconds();
  odometry_.update(measured, dt);

  // 5. Publish odom
  if (publish_odom_ && rt_odom_pub_ && rt_odom_pub_->trylock()) {
    auto& msg = rt_odom_pub_->msg_;
    msg.header.stamp = time;

    // Pose
    msg.pose.pose.position.x = odometry_.x();
    msg.pose.pose.position.y = odometry_.y();
    msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, odometry_.theta());
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();

    auto pose_cov = odometry_.poseCovariance();
    for (size_t i = 0; i < 36; ++i) msg.pose.covariance[i] = pose_cov[i];

    // Twist
    msg.twist.twist.linear.x  = measured.vx;
    msg.twist.twist.linear.y  = measured.vy;
    msg.twist.twist.angular.z = measured.wz;

    auto twist_cov = odometry_.twistCovariance();
    for (size_t i = 0; i < 36; ++i) msg.twist.covariance[i] = twist_cov[i];

    rt_odom_pub_->unlockAndPublish();
  }

  // 6. Publish TF
  if (publish_tf_ && tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp    = time;
    tf_msg.header.frame_id = odom_frame_id_;
    tf_msg.child_frame_id  = base_frame_id_;

    tf_msg.transform.translation.x = odometry_.x();
    tf_msg.transform.translation.y = odometry_.y();
    tf_msg.transform.translation.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, odometry_.theta());
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(tf_msg);
  }

  return controller_interface::return_type::OK;
}

}  // namespace robochief_ros2_control

PLUGINLIB_EXPORT_CLASS(robochief_ros2_control::OmniDriveController,
                       controller_interface::ControllerInterface)
