#include <gtest/gtest.h>

#include <cmath>
#include <vector>
#include <algorithm>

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

// --- slip feedforward -------------------------------------------------------

TEST(SlipFeedforward, ZeroGainIsNoOp) {
  Twist2D cmd{3.0, 1.0, 0.5};
  auto out = slip_feedforward(cmd, Twist2D{5.0, 5.0, 0.0}, 0.0);
  EXPECT_DOUBLE_EQ(out.vx, cmd.vx);
  EXPECT_DOUBLE_EQ(out.vy, cmd.vy);
  EXPECT_DOUBLE_EQ(out.wz, cmd.wz);
}

TEST(SlipFeedforward, ScalesWithAccelerationAndSpeed) {
  auto out = slip_feedforward(Twist2D{3.0, 0.0, 0.0}, Twist2D{5.0, 0.0, 0.0}, 0.02);
  EXPECT_NEAR(out.vx, 3.0 + 0.02 * 5.0 * 3.0, 1e-12);
  // Yaw carries no slip term, matching the Simulink model.
  EXPECT_DOUBLE_EQ(out.wz, 0.0);
}

TEST(SlipFeedforward, NoSpeedNoTerm) {
  // Standing still, however hard the stick is pushed: |v| = 0 kills the term,
  // so it cannot inject a kick from rest.
  auto out = slip_feedforward(Twist2D{0.0, 0.0, 0.0}, Twist2D{9.0, 0.0, 0.0}, 0.02);
  EXPECT_DOUBLE_EQ(out.vx, 0.0);
}

TEST(SlipFeedforward, BrakingSubtracts) {
  auto out = slip_feedforward(Twist2D{3.0, 0.0, 0.0}, Twist2D{-5.0, 0.0, 0.0}, 0.02);
  EXPECT_LT(out.vx, 3.0);
}

TEST(SlipFeedforward, ReversingAddsMagnitude) {
  // v and a both negative: the term must oppose motion's growth, not flip sign.
  auto out = slip_feedforward(Twist2D{-3.0, 0.0, 0.0}, Twist2D{-5.0, 0.0, 0.0}, 0.02);
  EXPECT_LT(out.vx, -3.0);
}

// --- wheel budget -----------------------------------------------------------

namespace {
double max_abs(const std::array<double, 3>& w) {
  double m = 0.0;
  for (double x : w) m = std::max(m, std::abs(x));
  return m;
}
constexpr double kCeiling = 196.3;   // measured on rc99, 2026-09-01
}  // namespace

TEST(WheelBudget, DisabledByNonPositiveLimit) {
  auto g = default_geometry();
  Twist2D t{9.0, 0.0, 2.0};
  EXPECT_EQ(budget_wheels(g, t, 0.0), inverse_kinematics(g, t));
  EXPECT_EQ(budget_wheels(g, t, -1.0), inverse_kinematics(g, t));
}

TEST(WheelBudget, UnderLimitIsBitIdentical) {
  auto g = default_geometry();
  Twist2D t{1.0, 0.5, 0.3};
  EXPECT_EQ(budget_wheels(g, t, kCeiling), inverse_kinematics(g, t));
}

TEST(WheelBudget, FitsUnderCeilingAndPreservesYaw) {
  auto g = default_geometry();
  Twist2D t{12.0, 0.0, 2.0};
  ASSERT_GT(max_abs(inverse_kinematics(g, t)), kCeiling) << "premise: mix overruns";

  auto w = budget_wheels(g, t, kCeiling);
  EXPECT_LE(max_abs(w), kCeiling + 1e-9);

  // The point of the whole function: yaw is untouched, translation gives way.
  auto got = forward_kinematics(g, w);
  EXPECT_NEAR(got.wz, t.wz, 1e-6);
  EXPECT_GT(got.vx, 0.0);
  EXPECT_LT(got.vx, t.vx);
}

TEST(WheelBudget, YawAloneOverBudgetDropsTranslation) {
  auto g = default_geometry();
  Twist2D t{5.0, 0.0, 60.0};
  auto w = budget_wheels(g, t, kCeiling);
  EXPECT_LE(max_abs(w), kCeiling + 1e-9);
  EXPECT_NEAR(forward_kinematics(g, w).vx, 0.0, 1e-6);
}
