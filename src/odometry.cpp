// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include "robochief_ros2_control/odometry.hpp"

#include <cmath>

namespace robochief_ros2_control {

void Odometry::reset() {
  x_ = 0.0;
  y_ = 0.0;
  theta_ = 0.0;
}

void Odometry::setParams(const Params& p) {
  params_ = p;
}

void Odometry::update(const Twist2D& body_vel, double dt) {
  // Second-order (midpoint) integration
  double theta_mid = theta_ + 0.5 * body_vel.wz * dt;
  x_ += (body_vel.vx * std::cos(theta_mid) - body_vel.vy * std::sin(theta_mid)) * dt;
  y_ += (body_vel.vx * std::sin(theta_mid) + body_vel.vy * std::cos(theta_mid)) * dt;
  theta_ += body_vel.wz * dt;
}

std::array<double, 36> Odometry::poseCovariance() const {
  std::array<double, 36> cov{};
  cov[0]  = params_.sigma_vx * params_.sigma_vx;
  cov[7]  = params_.sigma_vy * params_.sigma_vy;
  cov[35] = params_.sigma_wz * params_.sigma_wz;
  return cov;
}

std::array<double, 36> Odometry::twistCovariance() const {
  return poseCovariance();
}

}  // namespace robochief_ros2_control
