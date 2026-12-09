#!/usr/bin/env python3
"""Obstacle-avoiding waypoints for the spline planner: A* on a 1 m lattice, exact checks.

    route(start, goal, pts, arena)        -> [(x, y), ...] pruned polyline, start..goal
    plan_through(waypoints, pts, arena, limits) -> path_trajectory.Trajectory

pts = (N, 3) obstacle cloud from vicon_obstacles.py: x, y, and z = 0 for outline points
(<= 5 cm apart), z = 1 for interior fill (so the middle of an obstacle is not "free").
(N, 2) = outline only. A point blocks a robot centre closer than `inflate`; walls:
centres stay `wall` inside the arena.

The lattice (cell = 1 m) only decides which way round obstacles to go. Every node
and edge is checked against the points, not against cells, so obstacles never
blur into whole cells. A 1 m lattice alone misses 1 m gaps (the gap's centre line
must hit a lattice row within ~5 cm), so every gap between two obstacles also gets
nodes along its centre line. The A* path is pruned by line of sight, spline-planned
(path_trajectory.plan, yaw NaN = along the path), and the spline itself is checked:
where it cuts a corner, the polyline segment there gets a midpoint and it is
re-planned. No path / start or goal inside an obstacle -> NoPath, never a guess.
"""
import heapq
import math

import numpy as np
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

import path_trajectory

SAMPLE = 0.05       # m between collision samples along a segment
TOL = 0.025         # half the outline spacing: a point can be this much closer than it looks


class NoPath(ValueError):
    pass


class World:
    def __init__(self, pts, arena, inflate, wall):
        a = np.asarray(pts, float).reshape(len(pts), -1)
        self.pts = a[:, :2]
        self.outline = a[a[:, 2] < 0.5, :2] if a.shape[1] > 2 else self.pts
        self.tree = cKDTree(self.pts) if len(self.pts) else None
        self.x0, self.x1, self.y0, self.y1 = arena
        self.wall, self.min_d = wall, inflate + TOL
        self.esc = None                      # (start, relaxed clearance, radius): see allow_escape

    def allow_escape(self, start, esc_min=0.30, radius=1.0):
        """A robot that stopped a little too close to something (nearer than the clearance but still
        clear of its body, >= esc_min) must be able to leave: within `radius` of the start the
        required clearance drops to what it has now. Further out the normal clearance applies."""
        s = np.asarray(start[:2], float)
        d0 = self.tree.query(s)[0] if self.tree is not None else math.inf
        if esc_min <= d0 < self.min_d:
            self.esc = (s, d0 - 0.02, radius)

    def need(self, p, base):
        """Required clearance at each point of p (M, 2): `base`, relaxed near an escaping start."""
        n = np.full(len(p), base)
        if self.esc is not None:
            s, d, r = self.esc
            n[np.hypot(p[:, 0] - s[0], p[:, 1] - s[1]) < r] = min(base, d)
        return n

    def free(self, p):
        """Can the robot centre be at p (an array (M, 2))?"""
        p = np.atleast_2d(p)
        ok = ((p[:, 0] >= self.x0 + self.wall) & (p[:, 0] <= self.x1 - self.wall)
              & (p[:, 1] >= self.y0 + self.wall) & (p[:, 1] <= self.y1 - self.wall))
        if self.tree is not None:
            ok &= self.tree.query(p)[0] >= self.need(p, self.min_d)
        return ok

    def seg_free(self, a, b):
        n = max(int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / SAMPLE)), 1)
        t = np.linspace(0.0, 1.0, n + 1)[:, None]
        return bool(self.free(np.asarray(a) + (np.asarray(b) - a) * t).all())

    def gap_nodes(self, max_gap=2.5, reach=(0.75, 1.5, 2.25)):
        """Nodes on the centre line of every gap between two obstacles that a robot
        fits through (>= 2*min_d) but a lattice may not hit. The closest pair of
        points gives the gap's width and centre line across it; along it, nodes at
        +-reach (objects are <= ~1 m deep) lead in and out."""
        if len(self.outline) < 2:
            return []
        tree = cKDTree(self.outline)
        k, lab = connected_components(tree.sparse_distance_matrix(tree, 0.1), directed=False)
        if k < 2:
            return []
        out = []
        pts = [self.outline[lab == i] for i in range(k)]
        trees = [cKDTree(p) for p in pts]
        for i in range(k):
            for j in range(i + 1, k):
                d, idx = trees[j].query(pts[i])
                m = int(np.argmin(d))
                if not 2 * self.min_d <= d[m] <= max_gap:
                    continue
                a, b = pts[i][m], pts[j][idx[m]]
                c, t = (a + b) / 2, np.array([a[1] - b[1], b[0] - a[0]]) / d[m]
                out += [c + s * r * t for r in (0.0,) + reach for s in ((1,) if r == 0 else (-1, 1))]
        return out


def route(start, goal, pts, arena, cell=1.0, inflate=0.42, wall=0.3):
    """-> [(x, y), ...] from start to goal (pruned polyline). Raises NoPath."""
    w = World(pts, arena, inflate, wall)
    s, g = np.asarray(start[:2], float), np.asarray(goal[:2], float)
    w.allow_escape(s)
    for name, p in (('start', s), ('goal', g)):
        if not w.free(p)[0]:
            d = w.tree.query(p)[0] if w.tree is not None else math.inf
            raise NoPath(f'{name} ({p[0]:.2f}, {p[1]:.2f}) is inside an obstacle\'s clearance zone '
                         f'(nearest outline {d:.2f} m, needs {w.min_d:.2f}) or outside the arena')
    if w.seg_free(s, g):
        return [tuple(s), tuple(g)]

    xs = np.arange(w.x0 + cell / 2, w.x1, cell)
    ys = np.arange(w.y0 + cell / 2, w.y1, cell)
    lat = np.array([(x, y) for x in xs for y in ys])
    extra = w.gap_nodes()
    cand = np.vstack([lat] + ([np.array(extra)] if extra else []))
    nodes = np.vstack([s, g, cand[w.free(cand)]])          # 0 = start, 1 = goal
    tree = cKDTree(nodes)
    ok = {}

    def edge(i, j):
        key = (min(i, j), max(i, j))
        if key not in ok:
            ok[key] = w.seg_free(nodes[i], nodes[j])
        return ok[key]

    best, parent, heap = {0: 0.0}, {}, [(0.0, 0)]
    while heap:
        _, i = heapq.heappop(heap)
        if i == 1:
            break
        for j in tree.query_ball_point(nodes[i], 2.0 * cell):
            c = best[i] + float(np.hypot(*(nodes[j] - nodes[i])))
            if j != i and c < best.get(j, math.inf) and edge(i, j):
                best[j], parent[j] = c, i
                heapq.heappush(heap, (c + float(np.hypot(*(g - nodes[j]))), j))
    if 1 not in parent:
        raise NoPath(f'no obstacle-free route from ({s[0]:.1f}, {s[1]:.1f}) to ({g[0]:.1f}, {g[1]:.1f})')
    path, i = [1], 1
    while i != 0:
        i = parent[i]
        path.append(i)
    P = [tuple(nodes[i]) for i in reversed(path)]

    out, i = [P[0]], 0                                     # prune: farthest point in line of sight
    while i < len(P) - 1:
        j = len(P) - 1
        while j > i + 1 and not w.seg_free(P[i], P[j]):
            j -= 1
        out.append(P[j])
        i = j
    return out


def plan_through(waypoints, pts, arena, limits, cell=1.0, inflate=0.42, wall=0.3, refine=30):
    """waypoints [(x, y, yaw), ...] (first = current pose; the others are mandatory,
    in order). A* routes between each consecutive pair; the result is spline-planned
    with `limits` (path_trajectory.plan kwargs) and verified. Raises NoPath."""
    w = World(pts, arena, inflate, wall)
    w.allow_escape(waypoints[0])
    wps = [tuple(waypoints[0])]
    for a, b in zip(waypoints[:-1], waypoints[1:]):
        r = route(a, b, pts, arena, cell, inflate, wall)
        wps += [(x, y, math.nan) for x, y in r[1:-1]] + [tuple(b)]
    for _ in range(refine):
        traj = path_trajectory.plan(wps, **limits)
        P = traj.grid(0.02)[1][:, :2]
        bad = np.flatnonzero(~_clear(w, P, inflate - 0.03))
        if not len(bad):
            return traj
        q = P[bad[0]]
        W = np.array([p[:2] for p in wps])
        k = int(np.argmin([_seg_dist(q, W[i], W[i + 1]) for i in range(len(W) - 1)]))
        if np.hypot(*(W[k + 1] - W[k])) < 2 * path_trajectory.MIN_SPACING + 0.1:
            break
        wps.insert(k + 1, (*((W[k] + W[k + 1]) / 2), math.nan))
    raise NoPath(f'the spline through the route clips an obstacle near ({q[0]:.2f}, {q[1]:.2f})')


def _clear(w, P, need):
    if w.tree is None:
        return np.ones(len(P), bool)
    return w.tree.query(P)[0] >= w.need(P, need)


def _seg_dist(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
    return float(np.hypot(*(p - (a + t * ab))))
