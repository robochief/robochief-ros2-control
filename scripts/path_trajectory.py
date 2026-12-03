#!/usr/bin/env python3
"""Timed (x, y, yaw) trajectory through waypoints for the kiwi drive: path first, then speed.

1. Path: centripetal Catmull-Rom spline through the waypoints (passes through every
   one, no loops or overshoot between them), resampled at uniform arc length.
2. Heading: waypoint yaws (NaN = face along the path there), unwrapped so each turn
   takes the short way, splined over arc length -- so the heading follows the path,
   and wz = dyaw/ds * speed reaches zero exactly when the speed does.
3. Speed along the path: capped by
     v_max                      top speed
     sqrt(a_max / curvature)    lateral grip in curves
     w_max, alpha_max           yaw rate / yaw acceleration (from dyaw/ds, d2yaw/ds2)
     wheel_max                  every wheel, through the controller's kinematics
   then a forward pass (accelerate from 0) and a backward pass (brake to exactly 0 at
   the goal), both inside the grip circle sqrt(a_tan^2 + a_lat^2) <= a_max. a_dec
   (default a_max) sets the braking limit separately: on the 2026-11-13 straights
   rc99 accelerated at only ~3.3 m/s^2 but braked at ~4 without locking.
4. Jerk: the speed profile is box-filtered over `smooth` seconds, so acceleration
   ramps instead of stepping. The caps are first eroded by the distance covered in
   that window, so the filtered speed still respects them.

Replaced the uav_trajectories min-jerk port (2026-10-21): solving shape and timing
together swung 0.3-1 m wide of corners and off straight lines between unevenly
spaced waypoints, and interpolated heading in time, not along the path.

Waypoints closer than MIN_SPACING to the previous kept one are merged into it (the
later one wins, so the goal is never dropped): a few-cm leg, e.g. starting right next
to a route's first waypoint, has an arbitrary direction, and its auto heading made
the plan spin a full turn (rosbag2_2026_10_21-17_40_38, run 2). A plan whose
waypoints all share one x, y becomes a rotation in place to the last yaw.

    python3 path_trajectory.py      # self-check
"""
import math

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import minimum_filter1d

# Must match config/controllers.yaml (omni_drive_controller).
WHEEL_RADIUS = 0.0485
BASE_RADIUS = 0.165
WHEEL_ANGLES = np.radians([0.0, 120.0, 240.0])

DS = 0.01      # path resolution, m
DT = 0.005     # output time resolution, s
MIN_SPACING = 0.15   # m, see the module docstring
EPS = 1e-9


def wheel_speeds(vx_w, vy_w, wz, yaw):
    """Wheel angular speeds (rad/s) for a world-frame velocity at heading yaw."""
    c, s = np.cos(yaw), np.sin(yaw)
    vbx, vby = c * vx_w + s * vy_w, -s * vx_w + c * vy_w
    return np.stack([(-np.sin(a) * vbx + np.cos(a) * vby + BASE_RADIUS * wz) / WHEEL_RADIUS
                     for a in WHEEL_ANGLES])


def _catmull_rom(W, step=0.002):
    """Centripetal Catmull-Rom through W (k x 2). Returns points and the index of each waypoint."""
    P = np.vstack([2 * W[0] - W[1], W, 2 * W[-1] - W[-2]])
    out, idx = [W[:1]], [0]
    for i in range(1, len(P) - 2):
        p0, p1, p2, p3 = P[i - 1:i + 3]
        t1 = np.linalg.norm(p1 - p0) ** 0.5
        t2 = t1 + np.linalg.norm(p2 - p1) ** 0.5
        t3 = t2 + np.linalg.norm(p3 - p2) ** 0.5
        n = max(int(np.linalg.norm(p2 - p1) / step), 20)   # dense: curvature comes from finite differences
        t = np.linspace(t1, t2, n)[1:, None]
        a1 = (t1 - t) / t1 * p0 + t / t1 * p1
        a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
        a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
        b1 = (t2 - t) / t2 * a1 + t / t2 * a2
        b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
        out.append((t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2)
        idx.append(idx[-1] + n - 1)
    return np.vstack(out), np.array(idx)


def _profile(ds, vcap, a_max, kappa, a_dec=None):
    """Forward (a_max) / backward (a_dec, braking) passes: speed starts and ends at 0,
    tangential accel inside the grip circle."""
    v = vcap.copy()
    v[0] = v[-1] = 0.0
    for rng, prev, a in ((range(1, len(v)), -1, a_max), (range(len(v) - 2, -1, -1), 1, a_dec or a_max)):
        for i in rng:
            at2 = max(a ** 2 - (v[i + prev] ** 2 * kappa[i + prev]) ** 2, 0.0)
            v[i] = min(v[i], math.sqrt(v[i + prev] ** 2 + 2.0 * math.sqrt(at2) * ds))
    return v


class Trajectory:
    """sample(t) -> (pos, vel, acc), each [x, y, yaw] in the world frame; t clipped to [0, duration]."""

    def __init__(self, ts, P, V, A, knots):
        self.ts, self.P, self.V, self.A = ts, P, V, A
        self.knots = knots                 # time at each (kept) waypoint
        self.duration = float(ts[-1])

    def sample(self, t):
        t = min(max(t, 0.0), self.duration)
        def f(X):
            return np.array([np.interp(t, self.ts, X[:, k]) for k in range(3)])
        return f(self.P), f(self.V), f(self.A)

    def grid(self, dt=0.01):
        k = max(int(round(dt / DT)), 1)
        return self.ts[::k], self.P[::k], self.V[::k], self.A[::k]

    def peaks(self):
        P, V, A = self.P, self.V, self.A
        return dict(v=np.hypot(V[:, 0], V[:, 1]).max(), a=np.hypot(A[:, 0], A[:, 1]).max(),
                    w=np.abs(V[:, 2]).max(), alpha=np.abs(A[:, 2]).max(),
                    wheel=np.abs(wheel_speeds(V[:, 0], V[:, 1], V[:, 2], P[:, 2])).max())


def from_samples(ts, P, V=None, A=None):
    """Trajectory from a plan timed elsewhere (the fleet dispatcher), used as given.

    No re-timing: a fleet planner reserved space-time along exactly this schedule,
    so the robot must be at P(t) at t, not wherever this module's own speed profile
    would put it. ts: s from the plan start, strictly increasing. P: [x, y, yaw]
    (yaw unwrapped here, so a +-pi crossing does not spin the robot). V, A default
    to finite differences of P and V."""
    ts = np.asarray(ts, float)
    P = np.array(P, float)
    if len(ts) < 2 or P.shape != (len(ts), 3):
        raise ValueError(f'need >= 2 samples of [x, y, yaw], got {P.shape}')
    if ts[0] < 0.0 or np.any(np.diff(ts) <= 0.0):
        raise ValueError('sample times must start >= 0 and strictly increase')
    P[:, 2] = np.unwrap(P[:, 2])
    V = np.gradient(P, ts, axis=0) if V is None else np.asarray(V, float)
    A = np.gradient(V, ts, axis=0) if A is None else np.asarray(A, float)
    return Trajectory(ts, P, V, A, knots=np.array([ts[0], ts[-1]]))


def plan(waypoints, v_max=2.0, a_max=3.0, w_max=3.0, alpha_max=6.0, wheel_max=150.0, smooth=0.15, a_dec=0.0):
    """waypoints: [(x, y, yaw), ...], first = current pose. yaw NaN = face along the path.
    a_dec: braking limit, 0 = a_max."""
    W = np.array(waypoints, float)
    if len(W) < 2:
        raise ValueError('need at least 2 waypoints')
    kept = [0]
    for i in range(1, len(W)):
        if math.hypot(*(W[i, :2] - W[kept[-1], :2])) >= MIN_SPACING:
            kept.append(i)
        elif i == len(W) - 1 and len(kept) > 1:
            kept[-1] = i                     # goal replaces a too-close intermediate
    if kept[-1] != len(W) - 1:
        kept.append(len(W) - 1)              # goal within MIN_SPACING of the start: keep it
    keep = np.zeros(len(W), bool)
    keep[kept] = True
    keep[-1] = keep[-1] and math.hypot(*(W[-1, :2] - W[0, :2])) > 1e-3 or len(kept) > 2
    rotate_only = keep.sum() < 2

    if rotate_only:
        # Parameterise by the arc a wheel contact point travels, so the same
        # profile code runs on yaw: "speed" = BASE_RADIUS * wz.
        y0 = W[0, 2]
        y1 = W[-1, 2] if not math.isnan(W[-1, 2]) else y0
        y1 = y0 + (y1 - y0 + math.pi) % (2 * math.pi) - math.pi
        if abs(y1 - y0) < 1e-3:
            raise ValueError('already at the goal')
        s = np.linspace(0.0, abs(y1 - y0) * BASE_RADIUS, max(int(abs(y1 - y0) * BASE_RADIUS / DS * 4), 3))
        P = np.tile(W[0, :2], (len(s), 1))
        tang = np.zeros(len(s))
        kappa = np.zeros(len(s))
        psi = y0 + (y1 - y0) * s / s[-1]
        knot_s = np.array([0.0, s[-1]])
    else:
        W = W[keep]
        raw, idx = _catmull_rom(W[:, :2])
        d = np.r_[0.0, np.cumsum(np.hypot(*np.diff(raw, axis=0).T))]
        # Uniform steps that end exactly on the goal. arange + the remainder left a
        # sliver last step that _profile (one mean ds) braked through in no time: a
        # ~5 m/s^2 spike at the stop, and the grip check then slowed the whole plan
        # (18 m straight: 6.90 instead of 7.92 m/s from a start 3.5 mm off).
        s = np.linspace(0.0, d[-1], max(int(np.ceil(d[-1] / DS)), 2) + 1)
        P = np.c_[np.interp(s, d, raw[:, 0]), np.interp(s, d, raw[:, 1])]
        knot_s = d[idx]
        tang = np.unwrap(np.arctan2(np.gradient(P[:, 1], s), np.gradient(P[:, 0], s)))
        kappa = np.abs(np.gradient(tang, s))
        yaw = np.array([y if not math.isnan(y) else np.interp(k, s, tang) for y, k in zip(W[:, 2], knot_s)])
        yaw = np.r_[yaw[0], yaw[0] + np.cumsum((np.diff(yaw) + math.pi) % (2 * math.pi) - math.pi)]
        psi = CubicSpline(knot_s, yaw, bc_type='clamped')(s)

    lin = 0.0 if rotate_only else 1.0
    ds = float(np.diff(s).mean())
    dpsi = np.gradient(psi, s)
    ddpsi = np.gradient(dpsi, s)
    unit = np.abs(wheel_speeds(lin * np.cos(tang), lin * np.sin(tang), dpsi, psi)).max(0)  # rad/s per m/s
    vcap = np.minimum.reduce([
        np.full(len(s), v_max if not rotate_only else np.inf),
        np.sqrt(a_max / np.maximum(kappa, EPS)),
        w_max / np.maximum(np.abs(dpsi), EPS),
        np.sqrt(alpha_max / np.maximum(np.abs(ddpsi), EPS)),
        wheel_max / np.maximum(unit, EPS)])
    # Erode so the box filter below cannot lift the speed above a cap.
    vcap = minimum_filter1d(vcap, size=2 * int(np.ceil(vcap.max() * smooth / ds)) + 1, mode='nearest')
    a_rate = a_max if not rotate_only else alpha_max * BASE_RADIUS * 0.5
    d_rate = a_dec if a_dec > 0 and not rotate_only else a_rate
    a_lim = max(a_max, d_rate) if not rotate_only else a_max
    # The box filter re-times braking and cornering against each other, which can
    # push the total past the grip circle by a few tens of %; shrink the
    # tangential budget until the finished trajectory fits.
    for _ in range(6):
        tr = _timed(s, P, psi, tang, kappa, dpsi, knot_s, _profile(ds, vcap, a_rate, kappa, d_rate), lin, smooth)
        a_peak = tr.peaks()['a'] if not rotate_only else 0.0
        if a_peak <= a_lim * 1.02:
            break
        a_rate *= a_lim / a_peak
        d_rate *= a_lim / a_peak
    return tr


def _timed(s, P, psi, tang, kappa, dpsi, knot_s, v, lin, smooth):
    # Time-parameterise, then box-filter the speed. The filter preserves area, so
    # the distance covered is unchanged; the profile just gets `smooth` s longer.
    t_s = np.r_[0.0, np.cumsum(2.0 * np.diff(s) / np.maximum(v[1:] + v[:-1], EPS))]
    ts = np.arange(0.0, t_s[-1] + DT, DT)
    vt = np.interp(ts, t_s, v)
    k = max(int(round(smooth / DT)), 1)
    vt = np.convolve(np.r_[vt, np.zeros(k)], np.ones(k) / k)[:len(vt) + k]
    vt[-1] = 0.0
    ts = np.arange(len(vt)) * DT
    st = np.r_[0.0, np.cumsum((vt[1:] + vt[:-1]) / 2 * DT)]
    st *= s[-1] / st[-1]

    tg = np.interp(st, s, tang)
    pos = np.c_[np.interp(st, s, P[:, 0]), np.interp(st, s, P[:, 1]), np.interp(st, s, psi)]
    vel = np.c_[lin * vt * np.cos(tg), lin * vt * np.sin(tg), np.interp(st, s, dpsi) * vt]
    acc = np.gradient(vel, DT, axis=0)
    acc[0] = acc[-1] = 0.0
    return Trajectory(ts, pos, vel, acc, np.interp(knot_s, st, ts))


def loop_entry(pose, loop):
    """Index of the loop waypoint to join at: the nearest one still ahead
    (going towards it does not run against the loop direction), so a robot
    parked off the loop does not drive to waypoint 0 and turn back on itself."""
    n = len(loop)
    def ahead(i):
        (x0, y0), (x1, y1) = loop[i][:2], loop[(i + 1) % n][:2]
        return (x0 - pose[0]) * (x1 - x0) + (y0 - pose[1]) * (y1 - y0) > 0.0
    dist = [math.hypot(w[0] - pose[0], w[1] - pose[1]) for w in loop]
    cand = [i for i in range(n) if ahead(i)] or range(n)
    return min(cand, key=dist.__getitem__)


def _selftest():
    nan = float('nan')
    lim = dict(v_max=2.0, a_max=3.0, w_max=2.0, alpha_max=5.0, wheel_max=120.0)
    cases = {
        'L-turn':   [(0, 0, 0), (3, 0, nan), (3, 3, nan)],
        'uneven':   [(0, 0, 0), (0.5, 0, nan), (5, 0.5, nan), (5.3, 1, nan)],
        'square':   [(0, 0, 0), (3, 0, nan), (3, 3, nan), (0, 3, nan), (0, 0, 0)],
        'headings': [(0, 0, 0), (1.5, 0.5, nan), (2, 2, math.pi / 2), (0, 1.5, nan), (-0.5, -1, -3.0)],
    }
    for name, wps in cases.items():
        tr = plan(wps, **lim)
        W = np.array(wps, float)
        for w in W:   # passes through every waypoint
            assert np.hypot(*(tr.P[:, :2] - w[:2]).T).min() < 0.01, (name, w)
        for w, tk in zip(W, tr.knots):   # given yaws are hit at their waypoint
            if not math.isnan(w[2]):
                y = np.interp(tk, tr.ts, tr.P[:, 2])
                assert abs((y - w[2] + math.pi) % (2 * math.pi) - math.pi) < 0.02, (name, y, w[2])
        for i in (0, -1):   # starts and ends at rest in vx, vy, wz
            assert np.abs(tr.V[i]).max() < 1e-6, (name, tr.V[i])
        assert np.hypot(*(tr.P[-1, :2] - W[-1, :2])) < 1e-6, name
        _, v_mid, _ = tr.sample(tr.knots[1])   # drives through intermediate waypoints
        assert np.hypot(v_mid[0], v_mid[1]) > 0.2, (name, v_mid)
        p = tr.peaks()
        assert p['v'] <= lim['v_max'] * 1.01 and p['w'] <= lim['w_max'] * 1.05, (name, p)
        assert p['wheel'] <= lim['wheel_max'] * 1.02 and p['a'] <= lim['a_max'] * 1.15, (name, p)
        # Stays near the waypoint polyline (the min-jerk planner was 0.3-1 m off).
        seg = [(W[i, :2], W[i + 1, :2]) for i in range(len(W) - 1)]

        def dist(q):
            return min(np.linalg.norm(q - (a + np.clip(np.dot(q - a, b - a) / max(np.dot(b - a, b - a), EPS), 0, 1) * (b - a)))
                       for a, b in seg)
        dev = max(dist(q) for q in tr.P[::20, :2])
        assert dev < 0.45, (name, dev)
        print(f'{name:9s} T {tr.duration:5.2f} s  max off-polyline {dev:.2f} m  peaks ' +
              ', '.join(f'{k} {v:.2f}' for k, v in p.items()))
    # Starting 4.6 cm from a route's first waypoint must plan like the plain square:
    # it used to spin at the wz cap from the first instant (plan 34 s vs ~24 s).
    sq = [(-1.971, -2.036, -0.001), (-2, -2, nan), (2, -2, nan), (2, 2, nan), (-2, 2, nan), (-2, -2, 0.0)]
    t, ref = plan(sq, **lim), plan(sq[1:], **lim)
    t_spin = t.ts[np.argmax(np.abs(t.V[:, 2]) > 0.5 * lim['w_max'])]
    assert t.duration < ref.duration * 1.1 and t_spin > 1.0, (t.duration, ref.duration, t_spin)
    print(f'near-start T {t.duration:5.2f} s (square alone {ref.duration:.2f} s), no early spin')
    r = plan([(0, 0, 0), (0, 0, 2.5)], **lim)   # rotation in place
    assert abs(r.P[-1, 2] - 2.5) < 1e-6 and np.abs(r.V[-1]).max() < 1e-6 and np.abs(r.V[:, :2]).max() == 0
    assert r.peaks()['w'] <= lim['w_max'] * 1.05, r.peaks()
    print(f'rotate    T {r.duration:5.2f} s  peak wz {r.peaks()["w"]:.2f}')
    # Loop entry: CCW square; just past corner 1 heading to corner 2 -> join at 2,
    # parked outside near corner 0 -> 0, inside near corner 3's approach -> 3.
    sq = [(0, 0), (4, 0), (4, 4), (0, 4)]
    assert loop_entry((4.3, 0.5), sq) == 2, loop_entry((4.3, 0.5), sq)
    assert loop_entry((-0.5, -0.5), sq) == 0
    assert loop_entry((1.0, 3.6), sq) == 3
    # Separate braking limit: accelerates at a_max, brakes at a_dec, so it is faster.
    st = [(0, 0, 0), (18, 0, 0)]
    sym, asym = plan(st, v_max=10, a_max=3.3), plan(st, v_max=10, a_max=3.3, a_dec=4.0)
    ax = asym.A[:, 0]
    assert 3.2 < ax.max() < 3.4 and 3.9 < -ax.min() < 4.1, (ax.max(), ax.min())
    assert asym.duration < sym.duration and asym.peaks()['v'] > sym.peaks()['v'], (asym.duration, sym.duration)
    print(f'brake     T {asym.duration:5.2f} s (symmetric {sym.duration:.2f}), peak {asym.peaks()["v"]:.2f} m/s, '
          f'accel {ax.max():.2f} / brake {-ax.min():.2f}')
    # Plan speed must not hinge on the leftover of length / DS (a 3.5 mm start shift
    # cost 1 m/s of peak before the uniform resampling).
    pk = [plan([(x0, 0, 0), (18, 0, 0)], v_max=10, a_max=3.3, a_dec=4.0).peaks()['v'] for x0 in np.linspace(0, 0.02, 9)]
    assert max(pk) - min(pk) < 0.02, pk
    # Dispatched plans: 50 Hz samples with yaw wrapped to +-pi (as a wire format
    # carries it) must replay the plan they came from, without a 2*pi spin.
    src = plan([(0, 0, 3.0), (3, 0, nan), (3, 3, -3.0)], **lim)
    ts = np.arange(0.0, src.duration, 0.02)
    smp = np.array([src.sample(t)[0] for t in ts])
    smp[:, 2] = (smp[:, 2] + math.pi) % (2 * math.pi) - math.pi
    rp = from_samples(ts, smp)
    for t in np.linspace(0.0, ts[-1], 37):
        assert np.abs(rp.sample(t)[0] - src.sample(t)[0]).max() < 0.01, t
    assert np.abs(rp.V[:, 2]).max() < lim['w_max'] * 1.1, np.abs(rp.V[:, 2]).max()
    for bad in ([0.0, 0.0], [0.1]):
        try:
            from_samples(bad, np.zeros((len(bad), 3)))
            raise AssertionError(bad)
        except ValueError:
            pass
    print('from_samples replays a 50 Hz wrapped-yaw plan within 1 cm')
    print('selftest ok')


if __name__ == '__main__':
    _selftest()
