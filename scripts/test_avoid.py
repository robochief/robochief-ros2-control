#!/usr/bin/env python3
"""Offline check of the VFH avoidance: real planner + the follower's control law
(ff + P, reference clock held back by Avoider.lag) + Avoider, driving a laggy,
accel-limited holonomic robot with delayed poses. No ROS.

    python3 test_avoid.py            # asserts; prints one line per scenario
"""
import math
import sys
from collections import deque

import numpy as np

sys.path.insert(0, __import__('os').path.dirname(__file__))
from path_trajectory import plan          # noqa: E402
from vfh_avoid import Avoider             # noqa: E402
from vicon_obstacles import SQUARE, fill, outline   # noqa: E402
from grid_planner import NoPath, plan_through   # noqa: E402

ARENA = (-10.0, 10.0, -4.6, 6.0)
LIM = dict(v_max=2.0, a_max=3.0, w_max=3.0, alpha_max=6.0, wheel_max=150.0)

LIMIT = 2.0        # avoid_max_error [m]: corridor around the reference while avoiding
R_BODY = 0.22      # real body radius: a hit is closer than this to a box


def sdf_box(p, c):
    q = np.abs(np.asarray(p) - c) - 0.5
    return math.hypot(*np.maximum(q, 0)) + min(max(q), 0.0)


def run(wps, boxes, vmax, yaw=0.7, dt=0.02, delay=5, tau=0.15, a_lim=4.0, av=None, traj=None, known=(), log=None):
    """-> (status, min body-edge clearance to any box [m], time, avoider, max distance from the reference [m])"""
    traj = traj or plan(wps, v_max=vmax, a_max=3.0)
    pts = np.concatenate([outline(SQUARE, (bx, by, 0.0)) for bx, by in boxes]) if boxes else np.zeros((0, 2))
    av = av or Avoider()
    if known:                      # obstacles the plan was routed around
        av.set_known(np.concatenate([outline(SQUARE, (bx, by, 0.0)) for bx, by in known]))
    pos, vel = np.array(wps[0][:2], float), np.zeros(2)
    hist = deque([pos.copy()] * delay, maxlen=delay)         # pose as the follower sees it
    c, s = math.cos(yaw), math.sin(yaw)
    low, t, emax = math.inf, 0.0, 0.0
    while t < traj.duration + 30.0:
        t += dt
        pose = hist[0]
        t_ref = t - av.lag
        ref, v, a = traj.sample(t_ref)
        if t_ref >= traj.duration:
            v, a = np.zeros(3), np.zeros(3)
        e = ref[:2] - pose
        emax = max(emax, float(np.hypot(*e)))
        if t_ref >= traj.duration and np.hypot(*e) < 0.05:
            return 'reached', low - R_BODY, t, av, emax
        if np.hypot(*e) > (LIMIT if av.avoiding else 0.5):
            return 'tracking abort', low - R_BODY, t, av, emax
        vw = v[:2] + 0.25 * a[:2] + 1.5 * e
        out = av.step(pts, (pose[0], pose[1], yaw), (c * vw[0] + s * vw[1], -s * vw[0] + c * vw[1]), dt)
        if av.stuck:
            return 'blocked', low - R_BODY, t, av, emax
        cmd = np.array([c * out[0] - s * out[1], s * out[0] + c * out[1]])
        dv = (cmd - vel) * dt / tau
        n = np.hypot(*dv)
        vel = vel + (dv * a_lim * dt / n if n > a_lim * dt else dv)
        pos = pos + vel * dt
        hist.append(pos.copy())
        if log is not None:
            log.append((t, pos.copy(), ref[:2].copy(), cmd.copy(), av.avoiding, av.lag))
        for b in boxes:
            low = min(low, sdf_box(pos, b))
    return 'timeout', low - R_BODY, t, av, emax


def main():
    def line(name, res):
        status, clr, t, av, emax = res
        print(f'{name:34s} {status:15s} body-edge clearance {clr * 100:6.1f} cm  {t:5.1f} s  ref held {av.lag:4.1f} s  max off-reference {emax:4.2f} m')
        return res

    free = line('free drive 2 m/s, no obstacles', run([(0, 0, .7), (10, 0, .7)], [], 2.0))
    assert free[0] == 'reached' and free[3].lag == 0.0, 'no obstacles must not change anything'

    for v in (2.0, 5.0):
        for off in (0.0, 0.1):          # path through the 1 m gap, centred / 10 cm off
            r = line(f'1 m gap, {v:.0f} m/s, path {off * 100:.0f} cm off', run(
                [(0, off, .7), (16, off, .7)], [(8, 1.0), (8, -1.0)], v))
            assert r[0] == 'reached' and r[1] > 0.0, 'must pass the 1 m gap without touching'

    for v in (2.0, 5.0):
        r = line(f'box on the path, {v:.0f} m/s', run([(-8, 0, .7), (8, 0, .7)], [(0, 0)], v))
        assert r[1] > 0.0, 'must never touch the box'
        assert r[0] in ('reached', 'blocked'), 'must end in a goal or a controlled block, not a tracking abort'

    r = line('box beside path (planned clear)', run([(-8, 0, .7), (8, 0, .7)], [(0, 1.6)], 2.0))
    assert r[0] == 'reached' and r[3].lag < 0.3, 'a planned-around obstacle must not slow the robot'

    # ---- planner: obstacle-aware route + spline, then driven with the avoider on top ----
    def cloud(boxes):
        out = np.concatenate([outline(SQUARE, (bx, by, 0.0)) for bx, by in boxes])      # what the planner gets
        fl = np.concatenate([fill(SQUARE, (bx, by, 0.0)) for bx, by in boxes])
        return np.vstack([np.c_[out, np.zeros(len(out))], np.c_[fl, np.ones(len(fl))]])

    def planned(name, wps, boxes, v=2.0, extra=()):
        import time
        t0 = time.perf_counter()
        traj = plan_through(wps, cloud(boxes), ARENA, dict(LIM, v_max=v))
        ms = (time.perf_counter() - t0) * 1e3
        r = line(f'{name} [plan {ms:.0f} ms]', run(wps, list(boxes) + list(extra), v, traj=traj, known=boxes))
        return r

    r = planned('planned: box on the path', [(-8, 0, .7), (8, 0, .7)], [(0, 0)])
    assert r[0] == 'reached' and r[1] > 0.1 and r[3].lag < 0.05, 'planned around it: the avoider must stay out of it'

    wall = [(4, y) for y in (-4, -3, -2, -1, 1, 2, 3, 4, 5)]          # 1 m gap centred on y = 0
    r = planned('planned: through the 1 m gap', [(-8, 3, .7), (8, -3, .7)], wall)
    assert r[0] == 'reached' and r[1] > 0.1 and r[3].lag < 0.05
    r = planned('planned: gap, 5 m/s', [(-8, 3, .7), (8, -3, .7)], wall, v=5.0)
    assert r[0] == 'reached' and r[1] > 0.1

    r = planned('planned gap + NEW box in it, 2 m/s', [(-8, 3, .7), (8, -3, .7)], wall, extra=[(1.0, 0.45)])
    assert r[1] > 0.0 and r[0] in ('reached', 'blocked'), 'a new obstacle on a planned path must still be avoided'
    r = planned('planned gap + NEW box in it, 5 m/s', [(-8, 3, .7), (8, -3, .7)], wall, v=5.0, extra=[(1.0, 0.45)])
    assert r[1] > 0.0, 'closed gap at 5 m/s: a controlled stop (blocked / corridor abort) is fine, a hit is not'

    wall2 = [(4, y + 0.3) for y in (-4, -3, -2, -1, 1, 2, 3, 4, 5)]    # same, gap centre at y = 0.3 (off-lattice)
    r = planned('planned: gap centre 30 cm off-lattice', [(-8, 3, .7), (8, -3, .7)], wall2)
    assert r[0] == 'reached' and r[1] > 0.1

    for name, boxes, goal in (('no gap in the wall', wall + [(4, 0)], (8, -3)),
                              ('goal inside a box', [(0, 0)], (0.3, 0.2))):
        try:
            plan_through([(-8, 3, .7), (*goal, .7)], cloud(boxes), ARENA, LIM)
            raise AssertionError(name + ': must raise NoPath')
        except NoPath as e:
            print(f'{name:34s} NoPath: {str(e)[:70]}')

    av = Avoider()          # feed lost -> stop and report, never drive blind
    assert av.step(None, (0, 0, 0), (2.0, 0.0), 0.02) == (0.0, 0.0)
    for _ in range(600):
        av.step(None, (0, 0, 0), (2.0, 0.0), 0.02)
    assert av.stuck
    # a robot parked a little too close (0.38 m < 0.445 m clearance, body still clear) must be able to leave;
    # one that is practically touching (0.2 m) is refused
    box = np.vstack([outline(SQUARE, (0.0, 0.0, 0.0), 0.05), fill(SQUARE, (0.0, 0.0, 0.0), 0.2)])
    cloud = np.c_[box, np.r_[np.zeros(len(outline(SQUARE, (0, 0, 0), 0.05))), np.ones(len(fill(SQUARE, (0, 0, 0), 0.2)))]]
    tr = plan_through([(0.0, -0.88, 0.0), (0.0, -3.5, 0.0)], cloud, ARENA, LIM)     # 0.38 m below the box's lower edge
    assert tr.duration > 0
    try:
        plan_through([(0.0, -0.70, 0.0), (0.0, -3.5, 0.0)], cloud, ARENA, LIM)
        raise AssertionError('0.2 m from a box should be refused')
    except NoPath:
        pass
    print('start escape ok')
    print('ok')


if __name__ == '__main__':
    main()
