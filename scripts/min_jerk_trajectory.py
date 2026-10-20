#!/usr/bin/env python3
"""Timed (x, y, yaw) trajectory through waypoints for the kiwi drive.

The method of whoenig/uav_trajectories (mav_trajectory_generation, Richter/Bry/Roy):
piecewise 7th-order polynomials that pass through every waypoint, minimise the
integral of squared jerk, are C4-continuous across waypoints (so velocity and
acceleration never jump -- the robot drives through intermediate waypoints), and
start and end with velocity, acceleration and jerk all exactly zero. Yaw is a third
dimension with the same knots, so vx, vy and wz reach zero together at the goal.

Port of the linear (fixed segment-time) solver, numpy only. Instead of their
nlopt segment-time optimisation, segment times come from their own heuristic
(estimateSegmentTimes) and the whole trajectory is then stretched uniformly in
time until the tightest limit is exactly met:
  |v_xy| <= v_max      |a_xy| <= a_max (total, incl. centripetal: the grip circle)
  |wz|   <= w_max      |dwz/dt| <= alpha_max
  every wheel |speed| <= wheel_max (through the same kinematics as the controller)
Stretching by k scales velocities by 1/k and accelerations by 1/k^2, so this is
exact, and one limit is always active (time-optimal under uniform scaling).
ponytail: no per-segment time optimisation; add their nonlinear refinement if
long multi-waypoint plans come out visibly slow in one section only.

    python3 min_jerk_trajectory.py      # self-check
"""
import math

import numpy as np

N = 8                 # coefficients per segment (degree 7), as in genTrajectory.cpp
CONT = 4              # derivatives 1..CONT continuous at interior waypoints
END = 3               # derivatives 1..END zero at start and end (makeStartOrEnd)

# Must match config/controllers.yaml (omni_drive_controller).
WHEEL_RADIUS = 0.0485
BASE_RADIUS = 0.165
WHEEL_ANGLES = np.radians([0.0, 120.0, 240.0])


def _basis(t, d):
    """Row r with r @ c = d-th derivative of sum c_k t^k at t."""
    r = np.zeros(N)
    for k in range(d, N):
        r[k] = math.factorial(k) / math.factorial(k - d) * t ** (k - d)
    return r


def _jerk_cost(T):
    Q = np.zeros((N, N))
    for j in range(3, N):
        for k in range(3, N):
            p = j + k - 5
            Q[j, k] = (j * (j - 1) * (j - 2)) * (k * (k - 1) * (k - 2)) * T ** p / p
    return Q


def _solve_1d(w, T):
    """Min-jerk coefficients (m x N) through values w at knots with durations T."""
    m = len(T)
    n = m * N
    A, b = [], []

    def row(seg, t, d):
        r = np.zeros(n)
        r[seg * N:(seg + 1) * N] = _basis(t, d)
        return r

    for i in range(m):
        A += [row(i, 0.0, 0), row(i, T[i], 0)]
        b += [w[i], w[i + 1]]
    for d in range(1, END + 1):
        A += [row(0, 0.0, d), row(m - 1, T[-1], d)]
        b += [0.0, 0.0]
    for i in range(m - 1):
        for d in range(1, CONT + 1):
            A.append(row(i, T[i], d) - row(i + 1, 0.0, d))
            b.append(0.0)
    A, b = np.array(A), np.array(b)
    Q = np.zeros((n, n))
    for i in range(m):
        Q[i * N:(i + 1) * N, i * N:(i + 1) * N] = _jerk_cost(T[i])
    K = np.block([[2 * Q, A.T], [A, np.zeros((len(b), len(b)))]])
    sol = np.linalg.lstsq(K, np.r_[np.zeros(n), b], rcond=None)[0]
    return sol[:n].reshape(m, N)


def wheel_speeds(vx_w, vy_w, wz, yaw):
    """Wheel angular speeds (rad/s) for a world-frame velocity at heading yaw."""
    c, s = np.cos(yaw), np.sin(yaw)
    vbx, vby = c * vx_w + s * vy_w, -s * vx_w + c * vy_w
    return np.stack([(-np.sin(a) * vbx + np.cos(a) * vby + BASE_RADIUS * wz) / WHEEL_RADIUS
                     for a in WHEEL_ANGLES])


class Trajectory:
    """Evaluate with sample(t) -> (pos[3], vel[3], acc[3]) for (x, y, yaw); t clipped to [0, duration]."""

    def __init__(self, coeffs, T):
        self.coeffs = coeffs          # (3, m, N)
        self.T = np.asarray(T, float)
        self.knots = np.r_[0.0, np.cumsum(self.T)]
        self.duration = float(self.knots[-1])

    def sample(self, t):
        t = min(max(t, 0.0), self.duration)
        i = min(int(np.searchsorted(self.knots, t, side='right')) - 1, len(self.T) - 1)
        tau = t - self.knots[i]
        out = [np.array([self.coeffs[dim, i] @ _basis(tau, d) for dim in range(3)]) for d in range(3)]
        return out[0], out[1], out[2]

    def grid(self, dt=0.01):
        ts = np.arange(0.0, self.duration + 1e-9, dt)
        P, V, A = map(np.array, zip(*(self.sample(t) for t in ts)))
        return ts, P, V, A

    def peaks(self, dt=0.01):
        _, P, V, A = self.grid(dt)
        return dict(v=np.hypot(V[:, 0], V[:, 1]).max(), a=np.hypot(A[:, 0], A[:, 1]).max(),
                    w=np.abs(V[:, 2]).max(), alpha=np.abs(A[:, 2]).max(),
                    wheel=np.abs(wheel_speeds(V[:, 0], V[:, 1], V[:, 2], P[:, 2])).max())


def plan(waypoints, v_max=3.0, a_max=3.0, w_max=3.0, alpha_max=6.0, wheel_max=150.0):
    """waypoints: [(x, y, yaw), ...], first = current pose. yaw NaN = face the direction of travel.

    Yaw is unwrapped so each turn takes the short way. Returns a Trajectory.
    """
    pts = [list(p) for p in waypoints]
    if len(pts) < 2:
        raise ValueError('need at least 2 waypoints')
    for i, p in enumerate(pts):
        if math.isnan(p[2]):
            a, b = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]
            p[2] = math.atan2(b[1] - a[1], b[0] - a[0])
    for i in range(1, len(pts)):
        d = pts[i][2] - pts[i - 1][2]
        pts[i][2] = pts[i - 1][2] + (d + math.pi) % (2 * math.pi) - math.pi
    W = np.array(pts)
    # Drop repeated waypoints (zero-length segments make the system singular).
    keep = np.r_[True, np.hypot(np.diff(W[:, 0]), np.diff(W[:, 1])) + BASE_RADIUS * np.abs(np.diff(W[:, 2])) > 1e-4]
    W = W[keep]
    if len(W) < 2:
        raise ValueError('already at the goal')
    # estimateSegmentTimes (mav_trajectory_generation) with magic_fabian_constant 6.5,
    # on the (x, y, L*yaw) distance so pure rotations get time too.
    d = np.linalg.norm(np.diff(W * [1.0, 1.0, BASE_RADIUS], axis=0), axis=1)
    T = 2.0 * d / v_max * (1.0 + 6.5 * v_max / a_max * np.exp(-d / v_max * 2.0))
    for _ in range(3):   # the scale is exact; repeat only to absorb sampling error
        traj = Trajectory(np.array([_solve_1d(W[:, k], T) for k in range(3)]), T)
        p = traj.peaks()
        k = max(p['v'] / v_max, p['w'] / w_max, p['wheel'] / wheel_max,
                math.sqrt(p['a'] / a_max), math.sqrt(p['alpha'] / alpha_max))
        if abs(k - 1.0) < 1e-3:
            break
        T = T * k
    return traj


def _selftest():
    lim = dict(v_max=2.0, a_max=3.0, w_max=2.0, alpha_max=5.0, wheel_max=120.0)
    wps = [(0.0, 0.0, 0.0), (1.5, 0.5, math.nan), (2.0, 2.0, math.pi / 2), (0.0, 1.5, math.nan), (-0.5, -1.0, -3.0)]
    traj = plan(wps, **lim)
    # Passes through every waypoint at the knots (yaw unwrapped -> compare wrapped).
    for t, w in zip(traj.knots, wps):
        pos, _, _ = traj.sample(t)
        assert np.hypot(*(pos[:2] - w[:2])) < 1e-6, (t, pos, w)
        if not math.isnan(w[2]):
            assert abs((pos[2] - w[2] + math.pi) % (2 * math.pi) - math.pi) < 1e-6, (pos[2], w[2])
    # Starts and ends at rest in all three axes.
    for t in (0.0, traj.duration):
        _, v, a = traj.sample(t)
        assert np.abs(v).max() < 1e-6 and np.abs(a).max() < 1e-6, (t, v, a)
    # Drives through intermediate waypoints (does not stop there).
    _, v, _ = traj.sample(traj.knots[2])
    assert np.hypot(v[0], v[1]) > 0.2, v
    # No velocity/acceleration jump at the knots.
    for t in traj.knots[1:-1]:
        _, v0, a0 = traj.sample(t - 1e-6)
        _, v1, a1 = traj.sample(t + 1e-6)
        assert np.abs(v1 - v0).max() < 1e-4 and np.abs(a1 - a0).max() < 1e-3, t
    # Limits respected and one of them active.
    p = traj.peaks(0.002)
    ratios = [p['v'] / lim['v_max'], p['a'] / lim['a_max'], p['w'] / lim['w_max'],
              p['alpha'] / lim['alpha_max'], p['wheel'] / lim['wheel_max']]
    assert max(ratios) < 1.01 and max(ratios) > 0.98, ratios
    # Pure rotation in place and a 2-point plan also work.
    r = plan([(0.0, 0.0, 0.0), (0.0, 0.0, 3.0)], **lim)
    assert r.duration > 0 and np.abs(r.sample(r.duration)[1]).max() < 1e-6
    print(f'selftest ok: {len(wps)} waypoints in {traj.duration:.2f} s, peaks ' +
          ', '.join(f'{k} {v:.2f}' for k, v in p.items()))


if __name__ == '__main__':
    _selftest()
