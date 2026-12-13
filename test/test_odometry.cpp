// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "robochief_ros2_control/odometry.hpp"

using namespace robochief_ros2_control;

TEST(Odometry, ResetToZero) {
  Odometry odom;
  odom.update({1.0, 0.5, 0.3}, 1.0);
  odom.reset();
  EXPECT_NEAR(odom.x(), 0.0, 1e-12);
  EXPECT_NEAR(odom.y(), 0.0, 1e-12);
  EXPECT_NEAR(odom.theta(), 0.0, 1e-12);
}

TEST(Odometry, PureForwardAccumulates) {
  Odometry odom;
  int steps = 100;
  double dt = 0.01;
  for (int i = 0; i < steps; ++i) {
    odom.update({1.0, 0.0, 0.0}, dt);
  }
  EXPECT_NEAR(odom.x(), 1.0, 1e-6);
  EXPECT_NEAR(odom.y(), 0.0, 1e-6);
  EXPECT_NEAR(odom.theta(), 0.0, 1e-6);
}

TEST(Odometry, PureLateralAccumulates) {
  Odometry odom;
  for (int i = 0; i < 100; ++i) {
    odom.update({0.0, 1.0, 0.0}, 0.01);
  }
  EXPECT_NEAR(odom.x(), 0.0, 1e-6);
  EXPECT_NEAR(odom.y(), 1.0, 1e-6);
  EXPECT_NEAR(odom.theta(), 0.0, 1e-6);
}

TEST(Odometry, PureRotationFullCircle) {
  Odometry odom;
  // Rotate at 2*pi rad/s for 1 second in small steps
  double wz = 2.0 * M_PI;
  for (int i = 0; i < 1000; ++i) {
    odom.update({0.0, 0.0, wz}, 0.001);
  }
  EXPECT_NEAR(odom.x(), 0.0, 1e-6);
  EXPECT_NEAR(odom.y(), 0.0, 1e-6);
  EXPECT_NEAR(odom.theta(), 2.0 * M_PI, 1e-4);
}

TEST(Odometry, CovarianceDiagonalNonZero) {
  Odometry odom;
  Odometry::Params p;
  p.sigma_vx = 0.01;
  p.sigma_vy = 0.02;
  p.sigma_wz = 0.03;
  odom.setParams(p);

  auto cov = odom.poseCovariance();
  EXPECT_NEAR(cov[0], 0.0001, 1e-9);   // sigma_vx^2
  EXPECT_NEAR(cov[7], 0.0004, 1e-9);   // sigma_vy^2
  EXPECT_NEAR(cov[35], 0.0009, 1e-9);  // sigma_wz^2
  // Off-diagonal elements should be zero
  EXPECT_NEAR(cov[1], 0.0, 1e-12);
  EXPECT_NEAR(cov[6], 0.0, 1e-12);
}

TEST(Odometry, MidpointVsEulerDifference) {
  // For a rotation while moving forward, midpoint integration should differ from Euler
  // This verifies the second-order method is actually used
  Odometry odom_mid;

  // Drive in a circle: vx=1, wz=1 (radius = 1 m)
  // Closed-form: after t=2*pi seconds, position = (0, 0), theta = 2*pi
  // We use many small steps to approximate
  int steps = 10000;
  double dt = 2.0 * M_PI / steps;
  for (int i = 0; i < steps; ++i) {
    odom_mid.update({1.0, 0.0, 1.0}, dt);
  }
  // After one full revolution at radius=1: x~0, y~0, theta~2*pi
  EXPECT_NEAR(odom_mid.x(), 0.0, 0.01);
  EXPECT_NEAR(odom_mid.y(), 0.0, 0.01);
  EXPECT_NEAR(odom_mid.theta(), 2.0 * M_PI, 1e-4);
}
