#pragma once

#include <array>

namespace robochief_ros2_control {

struct OmniGeometry {
  double wheel_radius{0.05};
  double base_radius{0.195};
  std::array<double, 3> wheel_angles_rad{};
  std::array<bool, 3> invert{false, false, false};
};

struct Twist2D {
  double vx{0};
  double vy{0};
  double wz{0};
};

/// Compute per-wheel angular velocities from a body twist.
/// Positive joint rotation is about the outward radial axis
/// (robochief_description URDF convention):
/// w_i = (1/r) * [sin(theta_i)*vx - cos(theta_i)*vy - L*wz]
/// Invert flag negates the result for that wheel.
std::array<double, 3> inverse_kinematics(const OmniGeometry& g, const Twist2D& t);

/// Compute body twist from per-wheel angular velocities.
/// Uses the analytic pseudo-inverse of the kinematic matrix.
/// Invert flag is undone before computation.
Twist2D forward_kinematics(const OmniGeometry& g, const std::array<double, 3>& w);

}  // namespace robochief_ros2_control
