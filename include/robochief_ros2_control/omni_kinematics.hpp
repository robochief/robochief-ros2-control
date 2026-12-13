// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>

namespace robochief_ros2_control {

struct OmniGeometry {
  double wheel_radius{0.0485};
  double base_radius{0.165};
  std::array<double, 3> wheel_angles_rad{};
  std::array<bool, 3> invert{false, false, false};
};

struct Twist2D {
  double vx{0};
  double vy{0};
  double wz{0};
};

/// Compute per-wheel angular velocities from a body twist.
/// w_i = (1/r) * [cos(theta_i)*vx + sin(theta_i)*vy + L*wz]
/// Invert flag negates the result for that wheel.
std::array<double, 3> inverse_kinematics(const OmniGeometry& g, const Twist2D& t);

/// Compute body twist from per-wheel angular velocities.
/// Uses the analytic pseudo-inverse of the kinematic matrix.
/// Invert flag is undone before computation.
Twist2D forward_kinematics(const OmniGeometry& g, const std::array<double, 3>& w);

/// Move `current` toward `target` by at most one tick's worth of
/// acceleration. Translation is limited as a vector -- |dv| <= max_linear *
/// dt, along the direction of the change -- so the path direction does not
/// bend while ramping; yaw rate by |dwz| <= max_angular * dt. A limit <= 0
/// disables that axis. Applies to deceleration too.
Twist2D limit_acceleration(const Twist2D& current, const Twist2D& target,
                           double max_linear, double max_angular, double dt);

}  // namespace robochief_ros2_control
