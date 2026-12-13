// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <cmath>

#include "robochief_ros2_control/omni_kinematics.hpp"

namespace robochief_ros2_control {

/// One axis of feedforward + PID, ported from the estimator-branch Simulink
/// controller. Pure math, no ROS/rclcpp deps so it unit-tests standalone and
/// composes with omni_kinematics the same way.
///
/// With all gains 0 this is a passthrough (u = setpoint), so an axis left at
/// zero gains is exactly open-loop -- that is how the open-loop translation config
/// runs translation while closing the loop on yaw only.
struct PidGains {
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double i_clamp{0.0};  // |integral term| ceiling; <=0 disables anti-windup clamp
  // Errors smaller than this are treated as zero before both the P/D terms and
  // the integral. Without this, a real sensor's steady-state bias (an IMU
  // gyro-z never reads exactly 0 at rest) integrates forever and eventually
  // saturates i_clamp, commanding a real, sustained, unrequested wheel
  // velocity -- this happened on the robot within ~30s of activation,
  // with no cmd_vel ever published. 0.0 (the old, unsafe default) disables it.
  double deadband{0.0};
  // Time constant (s) with which the integral drains toward zero while the
  // error sits inside the deadband; <= 0 freezes it there instead (the old
  // behaviour). Freezing left the test robot holding the wind-up from a rotation's
  // overshoot (+-0.1..0.2 rad/s) after the robot stopped, commanding a slow
  // creep the deadband then hid from the integral forever. Draining only ever
  // moves the integral toward zero, so it cannot wind up from gyro bias.
  double i_leak_tau{0.0};
};

class AxisPid {
public:
  explicit AxisPid(const PidGains& g = {}) : g_(g) {}

  void set_gains(const PidGains& g) { g_ = g; }

  /// setpoint and measured in the same units (m/s or rad/s); dt in seconds.
  /// Returns the commanded value = setpoint (feedforward) + PID(error).
  double step(double setpoint, double measured, double dt) {
    if (dt <= 0.0) return setpoint;
    double error = setpoint - measured;
    const bool in_band = std::abs(error) < g_.deadband;
    if (in_band) error = 0.0;

    if (in_band && g_.i_leak_tau > 0.0) {
      integral_ *= std::max(0.0, 1.0 - dt / g_.i_leak_tau);
    } else {
      integral_ += error * dt;
    }
    double i_term = g_.ki * integral_;
    if (g_.i_clamp > 0.0) {
      if (i_term > g_.i_clamp) { i_term = g_.i_clamp; integral_ = i_term / g_.ki; }
      else if (i_term < -g_.i_clamp) { i_term = -g_.i_clamp; integral_ = i_term / g_.ki; }
    }

    const double derivative = (error - prev_error_) / dt;
    prev_error_ = error;

    return setpoint + g_.kp * error + i_term + g_.kd * derivative;
  }

  void reset() {
    integral_ = 0.0;
    prev_error_ = 0.0;
  }

  /// Clears only the integral. Unlike reset(), safe to call every tick: the
  /// derivative keeps its previous error, so it does not see a step from 0.
  void reset_integral() { integral_ = 0.0; }

private:
  PidGains g_;
  double integral_{0.0};
  double prev_error_{0.0};
};

/// One-pole (exponential) low-pass filter for smoothing a noisy measurement
/// before it enters a control loop -- e.g. a gyro-z reading with sample-to-
/// sample noise or real small-amplitude mechanical vibration (wheel-command
/// quantization exciting a genuine, if tiny, physical wobble the sensor
/// correctly picks up). Filtering the measurement damps the loop's reaction
/// to either source without touching the output path.
///
/// cutoff_hz <= 0 disables the filter (raw passthrough) -- the same "0 is a
/// no-op" convention as PidGains, so adding this never changes existing
/// behaviour until a robot's config explicitly turns it on.
class LowPassFilter1p {
public:
  explicit LowPassFilter1p(double cutoff_hz = 0.0) : cutoff_hz_(cutoff_hz) {}

  void set_cutoff(double cutoff_hz) { cutoff_hz_ = cutoff_hz; }

  double step(double raw, double dt) {
    // Seed with the first real sample rather than 0 -- otherwise the filter's
    // own startup transient (ramping from 0 up to the true value) looks like
    // a spurious command on activation.
    if (!have_value_) {
      value_ = raw;
      have_value_ = true;
      return value_;
    }
    if (cutoff_hz_ <= 0.0 || dt <= 0.0) {
      value_ = raw;
      return value_;
    }
    const double rc = 1.0 / (2.0 * M_PI * cutoff_hz_);
    const double alpha = dt / (rc + dt);
    value_ += alpha * (raw - value_);
    return value_;
  }

  void reset() {
    have_value_ = false;
    value_ = 0.0;
  }

private:
  double cutoff_hz_;
  double value_{0.0};
  bool have_value_{false};
};

/// Body-velocity controller: per-axis feedforward + PID on vx / vy / vyaw.
/// The open-loop-translation config sets vx/vy gains to 0 (open-loop translation) and
/// nonzero vyaw gains (closed-loop yaw), with vyaw feedback taken from the IMU
/// gyro-z reported in the MP1 uplink.
class VelocityController {
public:
  void set_gains(const PidGains& vx, const PidGains& vy, const PidGains& vyaw) {
    vx_.set_gains(vx);
    vy_.set_gains(vy);
    vyaw_.set_gains(vyaw);
  }

  /// setpoint = commanded body twist, measured = estimated/measured body twist,
  /// dt in seconds. Returns the corrected body twist to hand to the mixer.
  Twist2D step(const Twist2D& setpoint, const Twist2D& measured, double dt) {
    Twist2D out;
    out.vx = vx_.step(setpoint.vx, measured.vx, dt);
    out.vy = vy_.step(setpoint.vy, measured.vy, dt);
    out.wz = vyaw_.step(setpoint.wz, measured.wz, dt);
    return out;
  }

  void reset() {
    vx_.reset();
    vy_.reset();
    vyaw_.reset();
  }

  void reset_integrals() {
    vx_.reset_integral();
    vy_.reset_integral();
    vyaw_.reset_integral();
  }

private:
  AxisPid vx_;
  AxisPid vy_;
  AxisPid vyaw_;
};

}  // namespace robochief_ros2_control
