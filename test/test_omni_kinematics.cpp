#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "robochief_ros2_control/omni_kinematics.hpp"

using namespace robochief_ros2_control;

static OmniGeometry default_geometry() {
  OmniGeometry g;
  g.wheel_radius = 0.05;
  g.base_radius = 0.195;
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
  // Kinematic formula (outward-radial axis): w_i = (1/r)*[sin(theta_i)*vx - cos(theta_i)*vy - L*wz]
  // theta_0 = 0 deg: sin(0)=0, so w_0 = 0 for (vx=1, vy=0, wz=0)
  // theta_1 = 120 deg: sin(120)=+sqrt(3)/2 -> w_1 = +sqrt(3)/(2r)
  // theta_2 = 240 deg: sin(240)=-sqrt(3)/2 -> w_2 = -sqrt(3)/(2r)
  // w_1 and w_2 are opposite in sign
  auto g = default_geometry();
  Twist2D t{1.0, 0.0, 0.0};
  auto w = inverse_kinematics(g, t);

  EXPECT_NEAR(w[0], 0.0, 1e-9) << "Front wheel at 0 deg should have omega=0 for pure vx";
  EXPECT_NEAR(w[1], -w[2], 1e-9) << "Rear wheels should be equal and opposite for pure vx";
  EXPECT_GT(w[1], 0.0) << "Rear-left wheel at 120 deg should be positive for pure vx=1";
  EXPECT_LT(w[2], 0.0) << "Rear-right wheel at 240 deg should be negative for pure vx=1";
}

TEST(OmniKinematics, PureRotationAllWheelsEqual) {
  // w_i = (1/r)*[0*vx - 0*vy - L*wz] = -L*wz/r for all i
  auto g = default_geometry();
  Twist2D t{0.0, 0.0, 1.0};
  auto w = inverse_kinematics(g, t);

  EXPECT_NEAR(w[0], w[1], 1e-9) << "Pure rotation: all wheels should be equal";
  EXPECT_NEAR(w[1], w[2], 1e-9) << "Pure rotation: all wheels should be equal";

  double expected = -g.base_radius * 1.0 / g.wheel_radius;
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
