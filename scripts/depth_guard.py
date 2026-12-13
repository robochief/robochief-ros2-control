#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Depth-image -> "how far can I reverse?" for the rear-facing RealSense. No ROS.

The D455 sits at the back edge of the top plate, facing BACKWARD and upside down
(base_link -> camera_link: x=-0.15, z=0.07, pitch=pi).
Only a horizontal band of the image rows (`band`, fractions of the height, default the mid 30-80%)
is used: the rows above are floor right behind the robot, the rows below are ceiling.
Depth pixels are lifted into base_link with that extrinsic, the floor and everything
above robot height are cut, and the rest is remembered for `mem_s` seconds in the odom
frame so an obstacle that slips into the camera's blind zone (closer than min_range)
is still there.

What it does NOT see: anything nearer than min_range from the lens, i.e. the first
`blind` metres behind the rear edge, and anything lower than z_lo above the floor.
`Guard.view_ok` is False when too little of the image has a usable return (lens covered,
robot body in view, no depth): the caller must then refuse to move.
"""
import math

import numpy as np

# camera_link (x out of the lens, y left, z up) <- optical (x right, y down, z forward)
R_LINK_OPT = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def lift(depth_m, K, cam_xyz, cam_rpy, stride=4, rows=None):
    """(H,W) metres -> (pts (N,3) in base_link, Z (N,) depth). rows=(r0, r1) limits the image rows used."""
    r0, r1 = rows or (0, depth_m.shape[0])
    d = depth_m[r0:r1:stride, ::stride]
    v, u = np.mgrid[r0:r1:stride, 0:depth_m.shape[1]:stride]
    opt = np.stack([(u - K[0, 2]) * d / K[0, 0], (v - K[1, 2]) * d / K[1, 1], d], -1).reshape(-1, 3)
    return opt @ (rpy(*cam_rpy) @ R_LINK_OPT).T + np.asarray(cam_xyz), d.reshape(-1)


class Guard:
    def __init__(self, floor_z=-0.10, z_lo=0.06, z_hi=0.9, min_range=0.45, max_range=4.0,
                 half_w=0.33, rear=0.25, mem_s=2.0, min_valid=0.15, band=(0.30, 0.80), min_pts=3,
                 cam_xyz=(-0.15, 0.0, 0.07), cam_rpy=(0.0, math.pi, 0.0), stride=2):
        self.floor_z, self.z_lo, self.z_hi = floor_z, z_lo, z_hi
        self.min_range, self.max_range = min_range, max_range
        self.half_w, self.rear, self.mem_s, self.min_valid = half_w, rear, mem_s, min_valid
        self.cam_xyz, self.cam_rpy, self.stride, self.band, self.min_pts = cam_xyz, cam_rpy, stride, band, min_pts
        self.mem = []                       # [(t, (N,2) points in odom)]
        self.view_ok, self.coverage, self.near, self.t_frame = False, 0.0, 0.0, None

    @property
    def blind(self) -> float:
        """Metres behind the rear edge that the camera cannot see."""
        return max(self.min_range - (self.rear - abs(self.cam_xyz[0])), 0.0)   # rear-facing camera inside the footprint

    def reset(self) -> None:
        self.mem, self.view_ok, self.coverage, self.near, self.t_frame = [], False, 0.0, 0.0, None

    def update(self, depth_m, K, t, pose) -> None:
        """depth_m: (H,W) float metres, 0 = no return. pose = (x, y, yaw) of base_link in odom."""
        H = depth_m.shape[0]
        P, Z = lift(depth_m, K, self.cam_xyz, self.cam_rpy, self.stride, (int(self.band[0] * H), int(self.band[1] * H)))
        seen = Z >= self.min_range             # a return beyond the min range, however far, says "this ray is free or hit"
        self.coverage = float(seen.mean())
        self.near = float(((Z > 0) & (Z < self.min_range)).mean())      # returns inside the sensor's min range
        self.view_ok, self.t_frame = self.coverage >= self.min_valid, t
        h = P[:, 2] - self.floor_z
        P = P[seen & (Z <= self.max_range) & (h >= self.z_lo) & (h <= self.z_hi) & (np.abs(P[:, 1]) < self.half_w + 0.3)]
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        self.mem.append((t, np.stack([x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]], 1)))
        self.mem = [m for m in self.mem if t - m[0] <= self.mem_s]

    def free(self, pose) -> float:
        """Metres from the rear edge to the nearest remembered obstacle in the swept corridor
        (inf when none within max_range)."""
        if not self.mem:
            return math.inf
        x, y, yaw = pose
        q = np.concatenate([m[1] for m in self.mem]) - (x, y)
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]
        d = np.sort(-bx[(bx < -self.rear) & (np.abs(by) < self.half_w)] - self.rear)
        return float(d[self.min_pts - 1]) if len(d) >= self.min_pts else math.inf   # k-th nearest: lone flying pixels do not stop us
