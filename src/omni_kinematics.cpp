#include "robochief_ros2_control/omni_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robochief_ros2_control {

// 3x3 matrix stored row-major
using Mat3 = std::array<double, 9>;

static Mat3 mat_mul(const Mat3& A, const Mat3& B) {
  Mat3 C{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      C[i * 3 + j] = 0;
      for (int k = 0; k < 3; ++k) {
        C[i * 3 + j] += A[i * 3 + k] * B[k * 3 + j];
      }
    }
  }
  return C;
}

static Mat3 mat_transpose(const Mat3& A) {
  return {A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]};
}

static double mat_det(const Mat3& A) {
  return A[0] * (A[4] * A[8] - A[5] * A[7]) - A[1] * (A[3] * A[8] - A[5] * A[6]) +
         A[2] * (A[3] * A[7] - A[4] * A[6]);
}

static Mat3 mat_inv(const Mat3& A) {
  double det = mat_det(A);
  // If det is near zero the geometry is degenerate - return zeros
  if (std::abs(det) < 1e-12) return {};

  double inv_det = 1.0 / det;
  Mat3 inv{};
  inv[0] = (A[4] * A[8] - A[5] * A[7]) * inv_det;
  inv[1] = (A[2] * A[7] - A[1] * A[8]) * inv_det;
  inv[2] = (A[1] * A[5] - A[2] * A[4]) * inv_det;
  inv[3] = (A[5] * A[6] - A[3] * A[8]) * inv_det;
  inv[4] = (A[0] * A[8] - A[2] * A[6]) * inv_det;
  inv[5] = (A[2] * A[3] - A[0] * A[5]) * inv_det;
  inv[6] = (A[3] * A[7] - A[4] * A[6]) * inv_det;
  inv[7] = (A[1] * A[6] - A[0] * A[7]) * inv_det;
  inv[8] = (A[0] * A[4] - A[1] * A[3]) * inv_det;
  return inv;
}

// Build the kinematic matrix J (3x3):
// theta_i is the radial (axle) angle; positive joint rotation is about the
// OUTWARD radial axis (robochief_description convention), which drives the
// robot along the tangential direction theta_i - 90 deg.
// Row i: [sin(theta_i), -cos(theta_i), -L]
// so that r * w_i = J_row_i . [vx, vy, wz]
static Mat3 build_J(const OmniGeometry& g) {
  Mat3 J{};
  for (int i = 0; i < 3; ++i) {
    J[i * 3 + 0] = std::sin(g.wheel_angles_rad[i]);
    J[i * 3 + 1] = -std::cos(g.wheel_angles_rad[i]);
    J[i * 3 + 2] = -g.base_radius;
  }
  return J;
}

std::array<double, 3> inverse_kinematics(const OmniGeometry& g, const Twist2D& t) {
  double inv_r = 1.0 / g.wheel_radius;
  std::array<double, 3> w{};
  for (int i = 0; i < 3; ++i) {
    double theta = g.wheel_angles_rad[i];
    double wi = inv_r * (std::sin(theta) * t.vx - std::cos(theta) * t.vy - g.base_radius * t.wz);
    w[i] = g.invert[i] ? -wi : wi;
  }
  return w;
}

Twist2D forward_kinematics(const OmniGeometry& g, const std::array<double, 3>& w) {
  // Undo invert
  std::array<double, 3> w_eff{};
  for (int i = 0; i < 3; ++i) {
    w_eff[i] = g.invert[i] ? -w[i] : w[i];
  }

  // Build J and compute pseudo-inverse: pinv(J) = (J^T J)^{-1} J^T
  Mat3 J = build_J(g);
  Mat3 Jt = mat_transpose(J);
  Mat3 JtJ = mat_mul(Jt, J);
  Mat3 JtJ_inv = mat_inv(JtJ);
  Mat3 pinv = mat_mul(JtJ_inv, Jt);

  // body_vel = pinv * (r * w_eff)
  Twist2D t{};
  for (int j = 0; j < 3; ++j) {
    double rw = g.wheel_radius * w_eff[j];
    t.vx += pinv[0 * 3 + j] * rw;
    t.vy += pinv[1 * 3 + j] * rw;
    t.wz += pinv[2 * 3 + j] * rw;
  }
  return t;
}


Twist2D slip_feedforward(const Twist2D& cmd, const Twist2D& accel, double gain) {
  Twist2D out = cmd;
  if (gain != 0.0) {
    out.vx += gain * accel.vx * std::abs(cmd.vx);
    out.vy += gain * accel.vy * std::abs(cmd.vy);
  }
  return out;
}

std::array<double, 3> budget_wheels(const OmniGeometry& g, const Twist2D& cmd,
                                    double max_wheel_speed) {
  const std::array<double, 3> full = inverse_kinematics(g, cmd);
  if (max_wheel_speed <= 0.0) return full;

  double full_mag = 0.0;
  for (double w : full) full_mag = std::max(full_mag, std::abs(w));
  // Common case: it already fits. Return the single-call result rather than a
  // recomposed one, so the budget is bit-identical to no budget at all when it
  // is not binding -- recombining the two halves differs in the last ulp, which
  // would be a silent behaviour change on every ordinary command.
  if (full_mag <= max_wheel_speed) return full;

  // Split by superposition -- inverse_kinematics is linear, so the two parts
  // sum back to the full command, and going through it twice keeps the invert
  // flags and wheel angles in one place instead of re-deriving them here.
  const std::array<double, 3> w_tr = inverse_kinematics(g, Twist2D{cmd.vx, cmd.vy, 0.0});
  const std::array<double, 3> w_yaw = inverse_kinematics(g, Twist2D{0.0, 0.0, cmd.wz});

  double yaw_mag = 0.0;
  for (double w : w_yaw) yaw_mag = std::max(yaw_mag, std::abs(w));

  std::array<double, 3> out{};
  if (yaw_mag >= max_wheel_speed) {
    // Yaw alone fills the budget. Translation gets nothing; scaling yaw down to
    // fit is still better than clipping it per wheel, which would distort the
    // rotation into a translation.
    const double s = max_wheel_speed / yaw_mag;
    for (int i = 0; i < 3; ++i) out[i] = w_yaw[i] * s;
    return out;
  }

  // Reserve the yaw magnitude on every wheel, then fit translation in what is
  // left. Using the worst-case yaw magnitude for all three is conservative --
  // a per-wheel bound would allow slightly more translation -- but it cannot
  // overshoot on any wheel, and being wrong here means a wheel clips, which is
  // the failure this exists to prevent.
  const double headroom = max_wheel_speed - yaw_mag;
  double s = 1.0;
  for (double w : w_tr) {
    if (std::abs(w) > 1e-9) s = std::min(s, headroom / std::abs(w));
  }
  for (int i = 0; i < 3; ++i) out[i] = w_tr[i] * s + w_yaw[i];
  return out;
}

}  // namespace robochief_ros2_control
