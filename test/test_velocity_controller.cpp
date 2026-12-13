// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "robochief_ros2_control/velocity_controller.hpp"

using robochief_ros2_control::AxisPid;
using robochief_ros2_control::LowPassFilter1p;
using robochief_ros2_control::PidGains;
using robochief_ros2_control::Twist2D;
using robochief_ros2_control::VelocityController;

// Zero gains => pure passthrough (feedforward only). This is the open-loop
// translation config, so it must be exact.
TEST(VelocityController, zero_gains_passthrough) {
  AxisPid pid{PidGains{}};
  EXPECT_DOUBLE_EQ(pid.step(1.5, 0.3, 0.01), 1.5);
  EXPECT_DOUBLE_EQ(pid.step(-2.0, 5.0, 0.01), -2.0);
}

// P term: output = setpoint + kp*(setpoint - measured).
TEST(VelocityController, proportional_term) {
  AxisPid pid{PidGains{2.0, 0.0, 0.0, 0.0}};
  // error = 1.0 - 0.4 = 0.6 ; out = 1.0 + 2.0*0.6 = 2.2
  EXPECT_DOUBLE_EQ(pid.step(1.0, 0.4, 0.01), 2.2);
}

// I term accumulates error*dt and is clamped.
TEST(VelocityController, integral_accumulates_and_clamps) {
  AxisPid pid{PidGains{0.0, 1.0, 0.0, 0.5}};  // ki=1, i_clamp=0.5
  double out = 0.0;
  for (int i = 0; i < 100; ++i) out = pid.step(1.0, 0.0, 0.1);  // error=1 each step
  // integral would run to 10, but i_term is clamped to 0.5; out = setpoint + 0.5
  EXPECT_NEAR(out, 1.5, 1e-9);
}

TEST(VelocityController, reset_clears_state) {
  AxisPid pid{PidGains{0.0, 1.0, 0.0, 0.0}};
  pid.step(1.0, 0.0, 1.0);      // integral now 1.0
  pid.reset();
  // after reset, integral is 0 so a zero-error step returns exactly setpoint
  EXPECT_DOUBLE_EQ(pid.step(0.7, 0.7, 1.0), 0.7);
}

// The open-loop-translation config: open-loop translation, closed-loop yaw.
TEST(VelocityController, open_translation_closed_yaw) {
  VelocityController vc;
  vc.set_gains(PidGains{}, PidGains{}, PidGains{4.0, 0.0, 0.0, 0.0});
  Twist2D set{0.5, -0.3, 1.0};
  Twist2D meas{0.0, 0.0, 0.6};  // yaw lagging
  Twist2D out = vc.step(set, meas, 0.01);
  EXPECT_DOUBLE_EQ(out.vx, 0.5);   // translation passes through
  EXPECT_DOUBLE_EQ(out.vy, -0.3);
  // yaw: 1.0 + 4.0*(1.0 - 0.6) = 2.6
  EXPECT_DOUBLE_EQ(out.wz, 2.6);
}

TEST(VelocityController, dt_zero_is_safe) {
  AxisPid pid{PidGains{1.0, 1.0, 1.0, 0.0}};
  EXPECT_DOUBLE_EQ(pid.step(1.0, 0.0, 0.0), 1.0);  // no div-by-zero, returns setpoint
}

// --- LowPassFilter1p ---

TEST(LowPassFilter, cutoff_zero_is_passthrough) {
  LowPassFilter1p f;  // default cutoff 0.0
  EXPECT_DOUBLE_EQ(f.step(1.0, 0.01), 1.0);
  EXPECT_DOUBLE_EQ(f.step(5.0, 0.01), 5.0);
  EXPECT_DOUBLE_EQ(f.step(-3.0, 0.01), -3.0);
}

TEST(LowPassFilter, seeds_with_first_sample_no_startup_transient) {
  LowPassFilter1p f(1.0);  // 1 Hz cutoff
  // If the filter started from 0 internally, this first call would ramp up
  // from 0 rather than jumping straight to 10 -- that startup transient would
  // look like a spurious command on every activation.
  EXPECT_DOUBLE_EQ(f.step(10.0, 0.01), 10.0);
}

TEST(LowPassFilter, matches_first_order_iir_formula) {
  const double cutoff_hz = 5.0;
  const double dt = 0.01;
  const double rc = 1.0 / (2.0 * M_PI * cutoff_hz);
  const double alpha = dt / (rc + dt);

  LowPassFilter1p f(cutoff_hz);
  f.step(0.0, dt);  // seed at 0
  double expected = 0.0;
  for (int i = 0; i < 5; ++i) {
    expected += alpha * (1.0 - expected);
    EXPECT_NEAR(f.step(1.0, dt), expected, 1e-12);
  }
}

TEST(LowPassFilter, attenuates_high_frequency_chatter) {
  // A signal alternating +/-A every sample is about as high-frequency as a
  // fixed-rate loop can produce (Nyquist). A low cutoff relative to the
  // sample rate should collapse its amplitude sharply -- this is the actual
  // failure mode being fixed: a yaw oscillation seen on the robot that persisted
  // even with kd=0, i.e. noise/micro-vibration entering through the raw
  // measurement itself, not the derivative term.
  LowPassFilter1p f(2.0);  // 2 Hz cutoff
  const double dt = 0.01;  // 100 Hz, matches the controller's update_rate
  double lo = 0.0, hi = 0.0;
  for (int i = 0; i < 200; ++i) {
    double out = f.step((i % 2 == 0) ? 1.0 : -1.0, dt);
    if (i > 20) {  // past initial settling
      lo = std::min(lo, out);
      hi = std::max(hi, out);
    }
  }
  EXPECT_LT(hi - lo, 0.2) << "filtered amplitude should collapse well below "
                             "the raw +/-1.0 swing";
}

TEST(LowPassFilter, reset_clears_seeded_value) {
  LowPassFilter1p f(1.0);
  f.step(100.0, 0.01);
  f.reset();
  // After reset, the next call reseeds exactly rather than blending toward it.
  EXPECT_DOUBLE_EQ(f.step(0.0, 0.01), 0.0);
}

// Regression test for an oscillation seen on the robot: a zero setpoint against a
// small, constant, nonzero "measured" (a stand-in for real IMU gyro-z bias --
// no sensor reads exactly 0 at rest) integrated for ~30s of updates and
// saturated i_clamp, commanding a real, sustained, unrequested yaw rate with
// no cmd_vel ever published. deadband must swallow that bias before it ever
// reaches the integrator.
TEST(VelocityController, deadband_prevents_windup_from_sensor_bias) {
  const double bias = 0.005;      // measured at-rest gyro-z, rad/s
  const double dt = 0.01;         // 100 Hz, this controller's update_rate
  const int steps = 3000;         // 30 s, roughly how long the incident took

  // Without a deadband (the pre-incident default), sustained bias winds the
  // integral all the way to the clamp.
  {
    AxisPid pid{PidGains{5.5, 10.0, 0.02, 5.0}};  // incident's actual gains
    double out = 0.0;
    for (int i = 0; i < steps; ++i) out = pid.step(0.0, -bias, dt);
    EXPECT_GT(std::abs(out), 1.0)
        << "sanity check: bias must actually cause windup without a deadband, "
           "or this test is not reproducing the incident";
  }

  // With a deadband above the bias, the error is zeroed every step, so the
  // integral never moves and the output stays at the setpoint.
  {
    AxisPid pid{PidGains{5.5, 10.0, 0.02, 5.0, 0.02}};  // deployed config (2026-09-15)
    double out = 0.0;
    for (int i = 0; i < steps; ++i) out = pid.step(0.0, -bias, dt);
    EXPECT_DOUBLE_EQ(out, 0.0);
  }
}

// Seen on the robot: a rotation's overshoot left
// the integral wound (~-1.2 rad/s). Once the gyro settled inside the deadband
// the integral froze at ~-0.1..-0.2 rad/s and kept commanding a slow creep.
// With i_leak_tau it drains to ~0 instead; without it, it stays put.
TEST(VelocityController, integral_leaks_inside_deadband) {
  const double dt = 0.005;
  auto wound = [&](double leak_tau) {
    AxisPid pid{PidGains{5.5, 15.0, 0.02, 4.0, 0.02, leak_tau}};
    for (int i = 0; i < 20; ++i) pid.step(0.0, 0.5, dt);  // overshoot: winds to -0.75
    double out = 0.0;
    for (int i = 0; i < 400; ++i) out = pid.step(0.0, 0.01, dt);  // 2 s inside the band
    return out;  // setpoint 0, error 0 in band: the output is the integral term
  };
  EXPECT_NEAR(wound(0.0), -0.75, 1e-9) << "frozen: the creep the bag showed";
  EXPECT_NEAR(wound(0.3), 0.0, 0.002) << "2 s = ~6.7 tau of draining";
}

// The leak only moves the integral toward zero: a constant in-band bias
// cannot build it up from zero (the rule above still holds with the leak on).
TEST(VelocityController, integral_leak_cannot_wind_up_from_bias) {
  AxisPid pid{PidGains{5.5, 15.0, 0.02, 4.0, 0.02, 0.3}};
  double out = 0.0;
  for (int i = 0; i < 6000; ++i) out = pid.step(0.0, -0.005, 0.005);
  EXPECT_DOUBLE_EQ(out, 0.0);
}

// reset_integral() is called every tick while the command is zero, so it must
// not disturb the derivative: a reset of prev_error each tick would turn the D
// term into kd/dt * error, an extra proportional gain.
TEST(VelocityController, reset_integral_keeps_derivative_state) {
  AxisPid a{PidGains{0.0, 10.0, 0.02, 0.0}}, b{PidGains{0.0, 10.0, 0.02, 0.0}};
  a.step(0.0, 0.3, 0.005);
  b.step(0.0, 0.3, 0.005);
  a.reset_integral();
  // Same error again: D is 0 for both; only b still carries the integral.
  EXPECT_DOUBLE_EQ(a.step(0.0, 0.3, 0.005), 10.0 * -0.3 * 0.005);
  EXPECT_DOUBLE_EQ(b.step(0.0, 0.3, 0.005), 10.0 * -0.3 * 0.010);
}
