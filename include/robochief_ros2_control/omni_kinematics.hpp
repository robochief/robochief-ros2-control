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
///
/// sin/-cos, NOT cos/sin: wheel_angles_deg in controllers.yaml are the wheels'
/// MOUNTING positions around the base, while this needs their DRIVE directions,
/// which are tangential -- mounting + 90 deg. Reading the config angles as drive
/// directions yields a plausible-looking but wrong mapping; verified 2026-09-01
/// by fitting /joint_states against /cmd_vel, this form gives 8.9 rad/s RMS and
/// the cos/sin form 48.6. (An older copy of this header on rc99 documents the
/// cos/sin form and is simply wrong -- the code has always been sin/-cos.)
std::array<double, 3> inverse_kinematics(const OmniGeometry& g, const Twist2D& t);

/// Compute body twist from per-wheel angular velocities.
/// Uses the analytic pseudo-inverse of the kinematic matrix.
/// Invert flag is undone before computation.
Twist2D forward_kinematics(const OmniGeometry& g, const std::array<double, 3>& w);

/// Extra wheel speed to anticipate slip while accelerating.
///
/// Copied in spirit from the Simulink controller on the estimator branch of
/// robochief-matlab-controller, whose feedforward is
///   u = v*factor + a*30*abs(v)          [erpm]
/// A velocity-commanded wheel that is accelerating slips, so its surface speed
/// runs ahead of the ground speed actually achieved; the shortfall grows with
/// both the traction demand (a) and the speed it is scaled against (|v|). This
/// adds that back, per translation axis, BEFORE the mixer.
///
/// gain is the "30" and is empirical -- it is a tyre/floor property, not a
/// derivable constant. Default it to 0 and measure: drive a step and compare
/// Vicon speed against commanded speed, then raise gain until they match.
/// Yaw is deliberately untouched: their model feeds turning through a separate
/// linear factor with no slip term.
Twist2D slip_feedforward(const Twist2D& cmd, const Twist2D& accel, double gain);

/// Wheel commands for a body twist, with translation yielding to yaw when the
/// mix would exceed max_wheel_speed.
///
/// Measured on rc99 2026-09-01: no wheel ever exceeded 196.3 rad/s while the
/// stick could ask for 240. Plain clipping there is silently destructive on a
/// 3-wheel omni -- the wheels do not all saturate at once, and clipping one of
/// three turns a straight-line command into a yaw command the operator never
/// gave. Scaling translation instead keeps the mix feasible AND leaves the yaw
/// term intact, which is what heading_hold needs to have any authority at all
/// at speed. max_wheel_speed <= 0 disables the budget entirely.
std::array<double, 3> budget_wheels(const OmniGeometry& g, const Twist2D& cmd,
                                    double max_wheel_speed);

}  // namespace robochief_ros2_control
