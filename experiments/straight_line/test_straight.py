#!/usr/bin/env python3
"""Self-check: profile geometry, geofence maths and metrics on a synthetic run.
   python3 test_straight.py"""
import math

import numpy as np

from analyze import compute
from runner import inside, phase_times, profile, profile_length, stop_point

# Profile integrates to its advertised length and ends exactly at t3.
v, a, cruise, b = 3.0, 2.0, 10.0, 2.0
t1, t2, t3 = phase_times(v, a, cruise, b)
dt = 1e-4
ts = np.arange(0, t3, dt)
dist = sum(profile(t, v, a, cruise, b) for t in ts) * dt
assert abs(dist - profile_length(v, a, cruise, b)) < 1e-2, dist
assert profile(t3 + 1e-6, v, a, cruise, b) is None

# Stop point: 5 m/s, 2 m/s^2, 0.15 s -> 0.75 + 6.25 m along the velocity.
sx, sy = stop_point(0.0, 0.0, 0.0, 5.0, 2.0, 0.15)
assert abs(sx) < 1e-9 and abs(sy - 7.0) < 1e-9, (sx, sy)
zone = (-15, 15, -5, 5)
assert inside(0, 4.5, zone) and not inside(0, 4.5, zone, margin=1.0)

# Synthetic run in a rotated Vicon frame: known speed profile, a constant
# 0.05 rad/s yaw rate during cruise, 0.1 m of drift per 10 m of track.
h = math.radians(30)
go, x0, y0 = 1000.0, 2.0, -1.0
tt = np.arange(go - 1, go + t3 + 2, 1 / 200)
tr = tt - go
spd = np.array([profile(t, v, a, cruise, b) or 0.0 for t in tr])
s = np.cumsum(spd) / 200
e = 0.01 * s
yaw = h + 0.05 * np.clip(tr - t1, 0, t2 - t1)
X = x0 + s * math.cos(h) - e * math.sin(h)
Y = y0 + s * math.sin(h) + e * math.cos(h)
sig = {'vicon': np.array([tt, X, Y, yaw]), 'cmd': np.array([tt, spd]),
       'odom': np.array([tt, spd * 1.05]), 'gyro': None, 'batt': None}
meta = {'go_time': go, 'phases': [t1, t2, t3], 'start': [x0, y0, h], 'heading': h,
        'args': {'speed': v, 'accel': a, 'direction': 1}, 'labels': {'load_kg': '0'}}
m, _ = compute(sig, meta)
assert abs(m['cruise_speed'] - v) < 0.02 * v, m['cruise_speed']
assert abs(m['accel_achieved'] - a) < 0.1, m['accel_achieved']
assert abs(m['brake_achieved'] - b) < 0.1, m['brake_achieved']
assert abs(m['cruise_yaw_rate_mean'] - 0.05) < 0.005, m['cruise_yaw_rate_mean']
assert abs(m['accel_yaw_rate_mean']) < 0.005
assert abs(m['lateral_stop'] - 0.01 * profile_length(v, a, cruise, b)) < 0.01, m['lateral_stop']
assert abs(m['cruise_slip_pct'] - 5.0) < 0.5, m['cruise_slip_pct']
assert m['completed']
print('ok')
