// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>

#include "robochief_ros2_control/omni_kinematics.hpp"

namespace robochief_ros2_control {

class Odometry {
public:
  struct Params {
    double sigma_vx = 0.001;
    double sigma_vy = 0.001;
    double sigma_wz = 0.01;
  };

  void reset();
  void setParams(const Params& p);

  /// Integrate body velocity over dt using second-order (midpoint) method.
  void update(const Twist2D& body_vel, double dt);

  double x() const { return x_; }
  double y() const { return y_; }
  double theta() const { return theta_; }

  /// 6x6 pose covariance, row-major (diagonal: sigma_vx^2, sigma_vy^2, 0, 0, 0, sigma_wz^2)
  std::array<double, 36> poseCovariance() const;

  /// 6x6 twist covariance, same structure as pose covariance
  std::array<double, 36> twistCovariance() const;

private:
  double x_{0};
  double y_{0};
  double theta_{0};
  Params params_;
};

}  // namespace robochief_ros2_control
