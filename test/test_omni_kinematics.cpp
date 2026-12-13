// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "robochief_ros2_control/omni_kinematics.hpp"

using namespace robochief_ros2_control;

static OmniGeometry default_geometry() {
  OmniGeometry g;
  g.wheel_radius = 0.0485;
  g.base_radius = 0.165;
  // 0, 120, 240 degrees in radians
  g.wheel_angles_rad = {
    0.0,
    2.0 * M_PI / 3.0,
    4.0 * M_PI / 3.0,
  };
  g.invert = {false, false, false};
  return g;
}

TEST(OmniKinematics, ForwardInverseRoundTrip) {
  auto g = default_geometry();

  std::vector<Twist2D> twists = {
    {1.0, 0.0, 0.0},
    {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0},
    {0.5, 0.3, 0.2},
    {-1.0, 0.5, -0.3},
    {0.0, 0.0, 0.0},
  };

  for (const auto& t : twists) {
    auto w = inverse_kinematics(g, t);
    auto t2 = forward_kinematics(g, w);
    EXPECT_NEAR(t2.vx, t.vx, 1e-9) << "vx mismatch for twist (" << t.vx << "," << t.vy << "," << t.wz << ")";
    EXPECT_NEAR(t2.vy, t.vy, 1e-9) << "vy mismatch";
    EXPECT_NEAR(t2.wz, t.wz, 1e-9) << "wz mismatch";
  }
}

TEST(OmniKinematics, PureForwardWheel1ZeroAndSymmetry) {
  // Kinematic formula: w_i = (1/r)*[-sin(theta_i)*vx + cos(theta_i)*vy + L*wz]
  // theta_0 = 0 deg: -sin(0)=0, so w_0 = 0 for (vx=1, vy=0, wz=0)
  // theta_1 = 120 deg: -sin(120)=-sqrt(3)/2 -> w_1 = -sqrt(3)/(2r)
  // theta_2 = 240 deg: -sin(240)=+sqrt(3)/2 -> w_2 = +sqrt(3)/(2r)
  // w_1 and w_2 are opposite in sign
  auto g = default_geometry();
  Twist2D t{1.0, 0.0, 0.0};
  auto w = inverse_kinematics(g, t);

  EXPECT_NEAR(w[0], 0.0, 1e-9) << "Wheel 1 at 0 deg should have omega=0 for pure vx";
  EXPECT_NEAR(w[1], -w[2], 1e-9) << "Wheels 2 and 3 should be equal and opposite for pure vx";
  EXPECT_LT(w[1], 0.0) << "Wheel 2 at 120 deg should be negative for pure vx=1";
  EXPECT_GT(w[2], 0.0) << "Wheel 3 at 240 deg should be positive for pure vx=1";
}

TEST(OmniKinematics, PureRotationAllWheelsEqual) {
  // w_i = (1/r)*[0*vx + 0*vy + L*wz] = L*wz/r for all i
  auto g = default_geometry();
  Twist2D t{0.0, 0.0, 1.0};
  auto w = inverse_kinematics(g, t);

  EXPECT_NEAR(w[0], w[1], 1e-9) << "Pure rotation: all wheels should be equal";
  EXPECT_NEAR(w[1], w[2], 1e-9) << "Pure rotation: all wheels should be equal";

  double expected = g.base_radius * 1.0 / g.wheel_radius;
  EXPECT_NEAR(w[0], expected, 1e-9);
}

TEST(OmniKinematics, InvertFlagNegatesOutput) {
  auto g = default_geometry();
  g.invert[0] = true;

  Twist2D t{0.0, 1.0, 0.0};
  auto w_normal = inverse_kinematics(g, t);
  // With invert[0]=true, w[0] should be negated compared to no-invert
  g.invert[0] = false;
  auto w_no_invert = inverse_kinematics(g, t);
  g.invert[0] = true;
  auto w_inverted = inverse_kinematics(g, t);

  EXPECT_NEAR(w_inverted[0], -w_no_invert[0], 1e-12);
  EXPECT_NEAR(w_inverted[1], w_no_invert[1], 1e-12);
  EXPECT_NEAR(w_inverted[2], w_no_invert[2], 1e-12);
}

TEST(OmniKinematics, AccelLimitRampsAlongChangeDirection) {
  // 0 -> (3, 4) m/s at 10 m/s^2, 5 ms ticks: 0.05 m/s per tick along (0.6, 0.8).
  Twist2D cur{}, tgt{3.0, 4.0, 2.0};
  Twist2D out = limit_acceleration(cur, tgt, 10.0, 20.0, 0.005);
  EXPECT_NEAR(out.vx, 0.03, 1e-12);
  EXPECT_NEAR(out.vy, 0.04, 1e-12);
  EXPECT_NEAR(out.wz, 0.1, 1e-12);
  // Reaches the target after 5 m/s / 0.05 = 100 ticks and stays there.
  for (int i = 1; i < 101; ++i) out = limit_acceleration(out, tgt, 10.0, 20.0, 0.005);
  EXPECT_NEAR(out.vx, 3.0, 1e-9);
  EXPECT_NEAR(out.vy, 4.0, 1e-9);
  EXPECT_NEAR(out.wz, 2.0, 1e-9);
}

TEST(OmniKinematics, AccelLimitDeceleratesAndDisables) {
  Twist2D cur{2.0, 0.0, -1.0}, zero{};
  Twist2D out = limit_acceleration(cur, zero, 10.0, 20.0, 0.005);
  EXPECT_NEAR(out.vx, 1.95, 1e-12);
  EXPECT_NEAR(out.wz, -0.9, 1e-12);
  out = limit_acceleration(cur, zero, 0.0, 0.0, 0.005);  // both limits off
  EXPECT_EQ(out.vx, 0.0);
  EXPECT_EQ(out.wz, 0.0);
}
