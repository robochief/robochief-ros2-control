#!/usr/bin/env python3
"""Joystick intent + VFH obstacle avoidance -> /cmd_vel.

/joy_vel is *deflected* to the nearest obstacle-free heading rather than summed
with a repulsion vector. Summing is the textbook potential-field failure: it has
local minima (obstacle directly between you and where you're pushing cancels to
zero) and it oscillates in doorways. Deflection has neither, for the same amount
of code. See Borenstein & Koren VFH / Ulrich & Borenstein VFH+.

Robochief is holonomic, so the "steering angle" of classic VFH is just the
direction of the (vx, vy) vector -- yaw is passed through untouched, since
spinning in place sweeps no new ground.

Input is /livox/obstacles: ground_filter.py already cut the floor, and points
that survive its z-band are exactly the things worth avoiding. No clustering --
VFH bins points by bearing, so clusters would only discard information.

Run:  ros2 run robochief_ros2_control vfh_avoid.py --ros-args -p robot_radius:=0.4
"""
import math
import time
from dataclasses import dataclass

import numpy as np

TWO_PI = 2.0 * math.pi


def clearance_histogram(xy, n_sectors, r_infl, min_range, max_range):
    """Per-sector distance to the nearest obstacle that would hit the robot
    if it drove along that sector.

    xy: (N,2) obstacle points in base_link. Returns (n_sectors,) array, inf
    where free. Sector j is centred on bearing -pi + (j+0.5)*2pi/n_sectors.

    Exact swept-corridor test, not the textbook angular enlargement: driving
    along heading u, a point p blocks it if it is ahead (p.u > 0) and within
    r_infl of the line (|p x u| < r_infl) -- where the robot's *body* would clip
    it. The enlargement bins points by bearing first, and with 5 deg bins it
    closes a 1 m gap until ~3.5 m away. Cost is N x n_sectors, ~1000 x 180.
    """
    if len(xy) == 0:
        return np.full(n_sectors, np.inf)
    rng = np.hypot(xy[:, 0], xy[:, 1])
    xy = xy[(rng >= min_range) & (rng <= max_range)]
    th = -math.pi + (np.arange(n_sectors) + 0.5) * TWO_PI / n_sectors
    ux, uy = np.cos(th), np.sin(th)
    along = np.outer(xy[:, 0], ux) + np.outer(xy[:, 1], uy)
    lateral = np.abs(np.outer(xy[:, 1], ux) - np.outer(xy[:, 0], uy))
    return np.where((along > 0) & (lateral < r_infl), along, np.inf).min(axis=0, initial=np.inf)


def steer(xy, vx, vy, p, prev_theta=None, xy_known=None):
    """Deflect the commanded velocity vector around obstacles.

    Returns (vx_out, vy_out, clear) -- clear is the enlarged clearance
    histogram, handed back so the caller can publish it for RViz instead of
    recomputing it. Zero input -> zero output: this is an assistive filter, it
    never drives the robot on its own.
    """
    n = p['n_sectors']
    speed = math.hypot(vx, vy)
    if speed < 1e-3:
        return 0.0, 0.0, np.full(n, np.inf)

    clear = clearance_histogram(
        xy, n, p['robot_radius'] + p['safety_margin'],
        p['min_range'], p['max_range'])
    if xy_known is not None and len(xy_known):
        # Obstacles the route was planned around: only the body plus known_margin,
        # so tracking error cannot make the robot flee a gap it was planned through.
        clear = np.minimum(clear, clearance_histogram(
            xy_known, n, p['robot_radius'] + p['known_margin'], p['min_range'], p['max_range']))

    theta_d = math.atan2(vy, vx)
    sector_rad = TWO_PI / n
    centres = -math.pi + (np.arange(n) + 0.5) * sector_rad
    dev = np.abs((centres - theta_d + math.pi) % TWO_PI - math.pi)

    ok = (clear >= p['d_stop']) & (dev <= math.radians(p['max_deflect_deg']))
    if not ok.any():
        return 0.0, 0.0, clear  # boxed in; operator can still yaw out

    # Cost trades deviation from operator intent against clearance. Without the
    # clearance term the robot would drive straight at a pillar and creep to a
    # halt at d_stop instead of sidestepping it -- admissibility alone gives no
    # reason to turn until it is already too late.
    squeeze = 1.0 - np.clip(clear / p['d_slow'], 0.0, 1.0)
    cost = dev + math.radians(p['clear_weight_deg']) * squeeze
    if prev_theta is not None and p.get('hyst_deg'):
        # Stick to the side already taken: without it the choice flips left/right
        # every few ticks as the clearances change, and the robot chatters.
        cost = cost + math.radians(p['hyst_deg']) * np.abs(
            (centres - prev_theta + math.pi) % TWO_PI - math.pi) / math.pi
    j = np.flatnonzero(ok)[np.argmin(cost[ok])]

    # Ramp speed down with clearance in the direction actually taken.
    scale = (clear[j] - p['d_stop']) / max(p['d_slow'] - p['d_stop'], 1e-6)
    speed *= float(np.clip(scale, 0.0, 1.0))

    # Deflect toward the sector centre, but never past the commanded heading:
    # snapping to a 5 deg grid makes a clear path jitter.
    theta = theta_d if dev[j] < sector_rad * 0.5 else centres[j]
    return speed * math.cos(theta), speed * math.sin(theta), clear


@dataclass
class Avoider:
    """VFH filter for a time-referenced trajectory follower (wp_follower).

    step() deflects the follower's body-frame translation command around
    obstacle points (world frame, e.g. Vicon polygon outlines) and keeps the
    bookkeeping the follower needs to stay consistent while it is deflected:

    lag      seconds the reference clock is held back. The follower samples its
             plan at (now - lag), so a robot that was slowed or sidestepped
             does not run away from its reference and trip the tracking abort.
             Exactly 0 whenever nothing deflects, so free driving is unchanged.
    hold     >0 for hold_s after any deflection: the follower allows its wider
             avoid_max_error corridor while it is positive (re-converging too).
    stuck    True once the plan has been blocked for block_timeout seconds.
             No replanning: the follower stops and reports it.

    Speed-dependent distances: it starts slowing d_slow = v^2/a_brake +
    v*latency out. A linear speed ramp over that distance demands a_brake at
    its start and less after, so a_brake should be below the real braking
    limit (~4 m/s^2 on rc99).
    """
    robot_radius: float = 0.25    # body_radius 0.22 m rounded up
    margin: float = 0.12          # inflation; a 1 m gap leaves 0.5-0.37 = 0.13 m slack
    stop_gap: float = 0.10        # d_stop = robot_radius + margin + stop_gap
    a_brake: float = 3.0
    latency: float = 0.2          # Vicon + command lag [s]
    max_range: float = 15.0
    n_sectors: int = 180          # 2 deg
    max_deflect_deg: float = 90.0
    clear_weight_deg: float = 240.0   # sim-tuned: 120 parks ~6 s in front of a box, 180 swings too wide
    block_timeout: float = 10.0
    hold_s: float = 2.0
    known_margin: float = 0.03    # inflation for obstacles the plan already routes around
    known_tol: float = 0.15       # a point this close to the plan-time snapshot is 'known'
    hyst_deg: float = 60.0        # extra cost of flipping to the opposite heading
    a_slew: float = 4.0           # |dv/dt| limit on the output while avoiding [m/s^2]
    lag: float = 0.0
    blocked: float = 0.0
    hold: float = 0.0
    prev: tuple = None            # last output, for the slew limit
    theta: float = None           # heading of the last deflected output

    known: object = None          # cKDTree of the obstacle outline the plan was made with

    def set_known(self, pts):
        """Snapshot of the obstacles the current plan was routed around (None = none).
        Points of later clouds near it get known_margin, anything new or moved the full
        margin -- the planner owns known obstacles, the avoider the surprises."""
        from scipy.spatial import cKDTree
        self.known = cKDTree(pts) if pts is not None and len(pts) else None

    def reset(self):
        self.lag = self.blocked = self.hold = 0.0
        self.prev = self.theta = None

    @property
    def avoiding(self):
        return self.hold > 0.0

    @property
    def stuck(self):
        return self.blocked > self.block_timeout

    def step(self, pts, pose, v_nom, dt):
        """pts: (N,2) world obstacle points, or None = no feed (fail closed:
        stop). pose: (x, y, yaw). v_nom: (vx, vy) body frame. -> (vx, vy)."""
        speed = math.hypot(v_nom[0], v_nom[1])
        out = (v_nom[0], v_nom[1])
        if pts is None:
            out = (0.0, 0.0)
        elif speed >= 1e-3 and len(pts):
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            d = pts - (x, y)
            xy = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)
            old = None
            if self.known is not None:
                is_old = self.known.query(pts)[0] < self.known_tol
                xy, old = xy[~is_old], xy[is_old]
            r = self.robot_radius + self.margin
            d_stop = r + self.stop_gap
            d_slow = d_stop + speed ** 2 / self.a_brake + speed * self.latency
            p = dict(n_sectors=self.n_sectors, robot_radius=self.robot_radius,
                     safety_margin=self.margin, min_range=0.0,
                     max_range=max(self.max_range, d_slow + r), d_stop=d_stop,
                     d_slow=d_slow, max_deflect_deg=self.max_deflect_deg,
                     clear_weight_deg=self.clear_weight_deg, hyst_deg=self.hyst_deg,
                     known_margin=self.known_margin)
            out = steer(xy, v_nom[0], v_nom[1], p, self.theta, old)[:2]

        # The robot cannot change velocity instantly (lag, accel limit), VFH assumes
        # it can: while avoiding, the output moves at most a_slew*dt per tick.
        dev = math.hypot(out[0] - v_nom[0], out[1] - v_nom[1])
        if (dev > 0.05 + 0.05 * speed or self.hold > 0.0) and self.prev is not None:
            dx, dy = out[0] - self.prev[0], out[1] - self.prev[1]
            n, lim = math.hypot(dx, dy), self.a_slew * dt
            if n > lim:
                out = (self.prev[0] + dx * lim / n, self.prev[1] + dy * lim / n)
        self.prev = out
        self.theta = math.atan2(out[1], out[0]) if dev > 0.05 + 0.05 * speed and math.hypot(*out) > 0.1 else (
            self.theta if self.hold > 0.0 else None)

        # Share of the nominal motion that survived = how fast the reference may advance.
        rate = 1.0
        if speed > 1e-3 and out != (v_nom[0], v_nom[1]):    # exact: free driving never touches the clock
            rate = min(max((out[0] * v_nom[0] + out[1] * v_nom[1]) / speed ** 2, 0.0), 1.0)
        self.lag += (1.0 - rate) * dt
        self.blocked = self.blocked + dt if speed > 0.2 and rate < 0.05 else 0.0
        dev = math.hypot(out[0] - v_nom[0], out[1] - v_nom[1])   # after the slew: still deflected?
        self.hold = self.hold_s if dev > 0.05 + 0.05 * speed else max(self.hold - dt, 0.0)
        return out


def _demo():
    p = dict(n_sectors=72, robot_radius=0.35, safety_margin=0.15,
             min_range=0.25, max_range=6.0, d_stop=0.5, d_slow=1.5,
             max_deflect_deg=90.0, clear_weight_deg=120.0)

    empty = np.zeros((0, 2))
    assert steer(empty, 1.0, 0.0, p)[:2] == (1.0, 0.0), 'no obstacles -> passthrough'
    assert steer(empty, 0.0, 0.0, p)[:2] == (0.0, 0.0), 'no command -> no motion'

    # Wall dead ahead at 0.4 m: inside d_stop, and wide enough that no sector
    # within +-90 deg is admissible.
    wall = np.stack([np.full(200, 0.4), np.linspace(-2, 2, 200)], axis=1)
    assert steer(wall, 1.0, 0.0, p)[:2] == (0.0, 0.0), 'wall ahead -> stop'

    # Post 0.8 m ahead, open space around it: sidestep rather than crawl in.
    post = np.array([[0.8, 0.0], [0.8, 0.05], [0.8, -0.05]])
    ox, oy, _ = steer(post, 1.0, 0.0, p)
    assert math.hypot(ox, oy) > 0.1, 'post should not stop us'
    assert abs(oy) > 0.1, f'post should deflect sideways, got {(ox, oy)}'

    # Same post far off at 1.2 m: plenty of room, do not fight the operator.
    far = post + np.array([0.4, 0.0])
    fx, fy, _ = steer(far, 1.0, 0.0, p)
    assert fy == 0.0 and 0.0 < fx < 1.0, f'far post -> slow only, got {(fx, fy)}'

    # Post behind us must not affect forward motion.
    assert steer(-post, 1.0, 0.0, p)[:2] == (1.0, 0.0), 'rear obstacle ignored'

    # Self-hits inside min_range are ignored, not treated as a wall.
    assert steer(np.array([[0.1, 0.0]]), 1.0, 0.0, p)[:2] == (1.0, 0.0), 'min_range'
    print('ok')


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Point, Twist
    from sensor_msgs.msg import LaserScan, PointCloud2
    from visualization_msgs.msg import Marker, MarkerArray
    from tf2_ros import Buffer, TransformListener

    class VFHAvoid(Node):
        def __init__(self):
            super().__init__('vfh_avoid')
            # Geometry. robot_radius is body_radius from robochief.xacro
            # (0.22 m, 440 mm robot) rounded up; the rest are starting points.
            self.declare_parameter('robot_radius', 0.25)   # [m]
            self.declare_parameter('safety_margin', 0.15)  # [m] extra inflation
            self.declare_parameter('d_stop', 0.5)          # [m] refuse to enter
            self.declare_parameter('d_slow', 1.5)          # [m] full speed above
            self.declare_parameter('min_range', 0.25)      # [m] drop self-hits
            self.declare_parameter('max_range', 6.0)       # [m]
            self.declare_parameter('n_sectors', 72)        # 5 deg bins
            self.declare_parameter('max_deflect_deg', 90.0)
            # A fully-blocked heading costs this much deviation in the choice
            # of direction. Lower = obeys the stick more, dodges later.
            self.declare_parameter('clear_weight_deg', 120.0)
            # Mid360 is a non-repetitive scanner: one frame is sparse, so the
            # histogram is the min over the last few. Raise if gaps show.
            self.declare_parameter('hold_frames', 3)
            self.declare_parameter('stale_timeout', 0.5)   # [s] no cloud -> stop
            self.declare_parameter('cloud_topic', '/livox/obstacles')
            self.declare_parameter('joy_vel_topic', '/joy_vel')
            self.declare_parameter('cmd_vel_topic', '/cmd_vel')

            self.R = None            # base_link <- cloud frame
            self.t = np.zeros(3)
            self.frames = []         # recent (N,2) point arrays, base_link
            self.last_cloud = time.monotonic()  # stale clock starts now, not at epoch
            self.buf = Buffer()
            self.listener = TransformListener(self.buf, self)

            g = self.get_parameter
            self.pub = self.create_publisher(Twist, g('cmd_vel_topic').value, 10)
            # RViz: the histogram goes out as a LaserScan and the two velocity
            # vectors as arrows, so both render on stock displays -- no custom
            # plugin, no rviz config to install.
            self.pub_hist = self.create_publisher(LaserScan, '~/histogram', 1)
            self.pub_viz = self.create_publisher(MarkerArray, '~/markers', 1)
            self.create_subscription(
                PointCloud2, g('cloud_topic').value, self.cb_cloud,
                qos_profile_sensor_data)
            self.create_subscription(
                Twist, g('joy_vel_topic').value, self.cb_joy, 10)

        def cb_cloud(self, msg):
            if self.R is None:
                try:
                    tf = self.buf.lookup_transform(
                        'base_link', msg.header.frame_id, rclpy.time.Time())
                except Exception:
                    return  # static TF not in the buffer yet
                q = tf.transform.rotation
                x, y, z, w = q.x, q.y, q.z, q.w
                self.R = np.array([
                    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
                tr = tf.transform.translation
                self.t = np.array([tr.x, tr.y, tr.z])

            n = msg.width * msg.height
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            raw = raw[:n * msg.point_step].reshape(n, msg.point_step)
            off = {f.name: f.offset for f in msg.fields}
            xyz = np.empty((n, 3), dtype=np.float32)
            for i, name in enumerate(('x', 'y', 'z')):
                o = off[name]
                xyz[:, i] = raw[:, o:o + 4].copy().view('<f4')[:, 0]

            self.frames.append((xyz @ self.R.T + self.t)[:, :2])
            del self.frames[:-max(1, self.get_parameter('hold_frames').value)]
            self.last_cloud = time.monotonic()

        def cb_joy(self, msg):
            out = Twist()
            out.angular.z = msg.angular.z  # operator keeps full yaw authority

            stale = time.monotonic() - self.last_cloud
            if not self.frames or stale > self.get_parameter('stale_timeout').value:
                # Fail closed on translation: driving blind is worse than
                # stopping, and the operator sees it immediately.
                self.get_logger().warn(
                    f'no obstacle cloud for {stale:.1f}s -- translation blocked',
                    throttle_duration_sec=2.0)
                self.pub.publish(out)
                return

            p = {k: self.get_parameter(k).value for k in (
                'n_sectors', 'robot_radius', 'safety_margin', 'min_range',
                'max_range', 'd_stop', 'd_slow', 'max_deflect_deg',
                'clear_weight_deg')}
            xy = np.concatenate(self.frames)
            out.linear.x, out.linear.y, clear = steer(
                xy, msg.linear.x, msg.linear.y, p)
            self.pub.publish(out)
            self.publish_viz(clear, msg, out, p)

        def publish_viz(self, clear, cmd, out, p):
            stamp = self.get_clock().now().to_msg()
            n = len(clear)
            inc = TWO_PI / n

            # Enlarged clearance as a scan: each beam is how far the robot could
            # drive along that bearing before its body clips something. Fat cones
            # around thin obstacles are the inflation doing its job.
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, 'base_link'
            scan.angle_min = -math.pi + 0.5 * inc
            scan.angle_max = scan.angle_min + (n - 1) * inc
            scan.angle_increment = inc
            scan.range_min, scan.range_max = 0.0, float(p['max_range'])
            # inf reads as "no return" in RViz, which is what a free sector is.
            scan.ranges = [float(c) if np.isfinite(c) else float('inf')
                           for c in clear]
            self.pub_hist.publish(scan)

            def arrow(mid, vx, vy, rgb):
                m = Marker()
                m.header.stamp, m.header.frame_id = stamp, 'base_link'
                m.ns, m.id = 'vfh', mid
                m.type, m.action = Marker.ARROW, Marker.ADD
                m.pose.orientation.w = 1.0
                # Arrow from two points: length follows speed, so a slowed
                # command visibly shrinks rather than just rotating.
                m.points = [Point(x=0.0, y=0.0, z=0.1),
                            Point(x=vx, y=vy, z=0.1)]
                m.scale.x, m.scale.y, m.scale.z = 0.04, 0.09, 0.0
                m.color.r, m.color.g, m.color.b = rgb
                m.color.a = 1.0
                return m

            moving = math.hypot(out.linear.x, out.linear.y) > 1e-3
            asked = math.hypot(cmd.linear.x, cmd.linear.y) > 1e-3
            # Red output arrow = asked to move and refused (boxed in).
            colour = (0.2, 0.9, 0.3) if moving else (0.9, 0.1, 0.1)
            self.pub_viz.publish(MarkerArray(markers=[
                arrow(0, cmd.linear.x, cmd.linear.y, (0.4, 0.5, 1.0)),
                arrow(1, out.linear.x, out.linear.y,
                      colour if asked else (0.4, 0.5, 1.0)),
            ]))

    rclpy.init()
    rclpy.spin(VFHAvoid())


if __name__ == '__main__':
    import sys
    _demo() if '--demo' in sys.argv else main()
