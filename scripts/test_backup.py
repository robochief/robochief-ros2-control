#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Offline check of the depth-aware reverse: real Guard + Reverse control law driving a laggy,
accel-limited omni robot, with depth images RENDERED from a scene (floor + boxes) through the
D455 model (rear-facing, upside down, blind below min_range). No ROS.   python3 test_backup.py"""
import math
import sys
from collections import deque

import numpy as np

sys.path.insert(0, __import__('os').path.dirname(__file__))
from backup import Reverse, V_CAP                    # noqa: E402
from depth_guard import R_LINK_OPT, Guard, rpy       # noqa: E402

K = np.array([[388.4, 0, 321.2], [0, 388.4, 238.9], [0, 0, 1.0]])
W, H, DT, TAU, ACC = 640, 480, 0.02, 0.10, 3.0
CAM_XYZ, CAM_RPY, FLOOR = (-0.15, 0.0, 0.07), (0.0, math.pi, 0.0), -0.10
R_ROBOT = 0.22                                       # true body radius (hit = closer than this)


def render(pose, boxes, panel=False, stride=4):
    """Depth (m) seen by the camera at base pose (x,y,yaw): floor plane + vertical boxes (cx,cy,hx,hy,height above floor)."""
    x, y, yaw = pose
    v, u = np.mgrid[0:H:stride, 0:W:stride]
    ray = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1).reshape(-1, 3)
    d_base = ray @ (rpy(*CAM_RPY) @ R_LINK_OPT).T
    c, s = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    d_w = d_base @ Rz.T
    o_w = np.array([x, y, 0.0]) + Rz @ np.array(CAM_XYZ)
    Z = np.full(len(ray), 60.0)
    with np.errstate(divide='ignore', invalid='ignore'):
        tf = np.where(d_w[:, 2] < -1e-9, (FLOOR - o_w[2]) / d_w[:, 2], np.inf)     # floor, z = FLOOR
        Z = np.minimum(Z, np.where(tf > 0, tf, np.inf))
        for cx, cy, hx, hy, top in boxes:
            lo = np.array([cx - hx, cy - hy, FLOOR]); hi = np.array([cx + hx, cy + hy, FLOOR + top])
            t1, t2 = (lo - o_w) / d_w, (hi - o_w) / d_w
            tn, tx = np.minimum(t1, t2).max(1), np.maximum(t1, t2).min(1)
            Z = np.where((tn <= tx) & (tn > 0), np.minimum(Z, tn), Z)
    Z[Z > 8.0] = 0.0                                                              # beyond range: no return
    Z[Z < 0.30] = 0.0                                                             # below the sensor's min range
    D = Z.reshape(v.shape)
    D = np.kron(D, np.ones((stride, stride)))                                     # back to full size, Guard re-strides
    if panel:
        D[:] = 0.38                                                                # something 0.38 m from the lens
    return D


def run(boxes=(), dist=1.0, vmax=V_CAP, vy_bias=0.0, drop_at=None, panel=False, pose_delay=3, verbose=False):
    g = Guard(cam_xyz=CAM_XYZ, cam_rpy=CAM_RPY)
    pose = [0.0, 0.0, 0.3]; vel = np.zeros(3); pend = deque([tuple(pose)] * pose_delay)
    cmd = (0.0, 0.0, 0.0); r = None; t = 0.0; peak = 0.0; refused = None; ev = None; last_depth = -1.0
    while t < 30.0:
        if t >= last_depth + 1 / 15 and (drop_at is None or t < drop_at):           # 15 Hz depth, may drop out
            g.update(render(pose, boxes, panel), K, t, tuple(pend[0])); last_depth = t
        fresh = g.t_frame is not None and t - g.t_frame <= 0.4
        if r is None and t >= 0.5:                                                    # goal arrives after 0.5 s of depth
            if not (fresh and g.view_ok):
                refused = 'no fresh depth' if not fresh else 'view obstructed'; break
            r = Reverse(dist, tuple(pend[0]), vmax)
        if r is not None:
            if not fresh:
                ev = 'aborted: depth lost'; cmd = (0.0, 0.0, 0.0)
            elif not g.view_ok:
                ev = 'blocked' if g.near > 0.3 else 'aborted: view'; cmd = (0.0, 0.0, 0.0)
            else:
                e, c_ = r.step(tuple(pend[0]), g.free(tuple(pend[0])), DT)
                if e:
                    ev = e; cmd = (0.0, 0.0, 0.0)
                else:
                    cmd = c_
        # plant: first-order lag + accel limit, body-frame command, small lateral slip bias
        tgt = np.array([cmd[0], cmd[1] + (vy_bias if cmd[0] else 0.0), cmd[2]])      # slip only while driving
        dv = np.clip((tgt - vel) * (1 - math.exp(-DT / TAU)), -ACC * DT, ACC * DT); vel = vel + dv
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose[0] += (c * vel[0] - s * vel[1]) * DT; pose[1] += (s * vel[0] + c * vel[1]) * DT; pose[2] += vel[2] * DT
        pend.append(tuple(pose)); pend.popleft()
        peak = max(peak, math.hypot(vel[0], vel[1]))
        t += DT
        if ev and math.hypot(vel[0], vel[1]) < 0.01 and t > 1:
            break
    s_trav = -((pose[0]) * math.cos(0.3) + pose[1] * math.sin(0.3))
    xt = -pose[0] * math.sin(0.3) + pose[1] * math.cos(0.3)
    # true clearance from the rear of a 0.22 m body to the nearest box face along the corridor
    gap = math.inf
    for cx, cy, hx, hy, _ in boxes:
        for px in np.linspace(cx - hx, cx + hx, 21):
            for py in np.linspace(cy - hy, cy + hy, 21):
                gap = min(gap, math.hypot(px - pose[0], py - pose[1]) - R_ROBOT)
    if verbose:
        print(f'   -> {ev or refused}: traveled {s_trav:.2f} m, peak {peak:.2f} m/s, cross-track {xt * 100:.1f} cm, clearance {gap:.2f} m')
    return dict(ev=ev, refused=refused, s=s_trav, xt=xt, peak=peak, gap=gap)


def box_behind(dist_from_rear, off=0.0, size=0.5, top=0.5):
    """Box (0.5 m square, 0.5 m tall) whose near face is dist_from_rear behind the rear edge (0.25 m) of the robot at the origin, heading 0.3 rad."""
    c, s = math.cos(0.3), math.sin(0.3)
    d = 0.25 + dist_from_rear + size / 2
    return [(-c * d - s * off, -s * d + c * off, size / 2, size / 2, top)]


if __name__ == '__main__':
    print('blind zone behind the rear edge: %.2f m' % Guard(cam_xyz=CAM_XYZ, cam_rpy=CAM_RPY).blind)
    print('1. free floor, 1.0 m, asked for 5 m/s, 2 cm/s sideways slip')
    a = run(dist=1.0, vmax=5.0, vy_bias=0.02, verbose=True)
    assert a['ev'] == 'done' and abs(a['s'] - 1.0) < 0.06 and abs(a['xt']) < 0.06 and a['peak'] <= V_CAP + 0.03, a
    print('2. 0.5 m box 1.0 m behind the rear edge, asked for 2.0 m')
    b = run(box_behind(1.0), dist=2.0, verbose=True)
    assert b['ev'] == 'blocked' and b['gap'] >= 0.5 and b['s'] > 0.3, b
    print('3. same box 0.7 m to the side: not in the corridor, drives through')
    c = run(box_behind(1.0, off=0.7), dist=1.5, verbose=True)
    assert c['ev'] == 'done', c
    print('4. depth drops out 1 s into the move: stops')
    d = run(dist=2.0, drop_at=1.5, verbose=True)
    assert d['ev'] == 'aborted: depth lost' and d['s'] < 1.2, d
    print('5. view obstructed (something 0.38 m from the lens): refuses to move')
    e = run(dist=1.0, panel=True, verbose=True)
    assert e['refused'] == 'view obstructed', e
    print('6. box only 0.45 m behind the rear edge: closer than the 0.5 m standoff, never moves')
    f = run(box_behind(0.45), dist=1.0, verbose=True)
    assert f['ev'] == 'blocked' and f['s'] < 0.05, f
    print('7. a person (0.15 m wide, 1.7 m tall) 1.5 m behind, slow 0.2 m/s: stops 0.5 m short')
    g = run(box_behind(1.5, size=0.15, top=1.7), dist=2.0, vmax=0.2, verbose=True)
    assert g['ev'] == 'blocked' and g['gap'] >= 0.5, g
    print('8. a thin 3 cm pole 1.5 m behind: seen too')
    h = run(box_behind(1.5, size=0.03, top=1.0), dist=2.0, verbose=True)
    assert h['ev'] == 'blocked' and h['gap'] >= 0.5, h
    print('all backup checks pass')
