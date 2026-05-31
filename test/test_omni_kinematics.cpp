#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "robochief_ros2_control/omni_kinematics.hpp"

using namespace robochief_ros2_control;

static OmniGeometry default_geometry() {
  OmniGeometry g;
  g.wheel_radius = 0.0485;
  g.base_radius = 0.165;
  // 90, 210, 330 degrees in radians
  g.wheel_angles_rad = {
    M_PI / 2.0,
    7.0 * M_PI / 6.0,
    11.0 * M_PI / 6.0,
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
  // Kinematic formula: w_i = (1/r)*[cos(theta_i)*vx + sin(theta_i)*vy + L*wz]
  // theta_1 = 90 deg: cos(90)=0, so w_1 = 0 for (vx=1, vy=0, wz=0)
  // theta_2 = 210 deg: cos(210)=-sqrt(3)/2 -> w_2 = -sqrt(3)/(2r)
  // theta_3 = 330 deg: cos(330)=+sqrt(3)/2 -> w_3 = +sqrt(3)/(2r)
  // w_2 and w_3 are opposite in sign
  auto g = default_geometry();
  Twist2D t{1.0, 0.0, 0.0};
  auto w = inverse_kinematics(g, t);

  EXPECT_NEAR(w[0], 0.0, 1e-9) << "Wheel 1 at 90 deg should have omega=0 for pure vx";
  EXPECT_NEAR(w[1], -w[2], 1e-9) << "Wheels 2 and 3 should be equal and opposite for pure vx";
  EXPECT_LT(w[1], 0.0) << "Wheel 2 at 210 deg should be negative for pure vx=1";
  EXPECT_GT(w[2], 0.0) << "Wheel 3 at 330 deg should be positive for pure vx=1";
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
