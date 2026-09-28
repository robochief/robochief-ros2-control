#!/usr/bin/env python3
"""Straight-line drive runner: preflight, deadman arming, geofenced profile.

One invocation = one run. Normally started by run.sh, which also records the
bag and runs the analysis. Exit codes: 0 done, 1 preflight failed,
2 bad arguments (argparse), 3 never armed, 4 aborted mid-run.

Safety model (every tick, 100 Hz):
  - deadman (joystick button) must be held, and /joy must be fresh
  - Vicon must be fresh, the robot inside the zone, and the predicted stopping
    point (current velocity, --brake-assumed decel, --react latency) inside the
    zone shrunk by --margin
  - yaw rate, cross-track error, battery voltage and wheel/Vicon slip limits
Any fault -> zero Twist, held for 2 s, then exit. Zero on /cmd_vel makes the
VESCs brake by regen; if this process dies instead, the controller's
cmd_vel_timeout zeroes the wheels on its own.
"""
import argparse
import json
import math
import sys
import time
from collections import deque


def profile(t, v, a, cruise, b):
    """Commanded body speed (m/s, >= 0) at t s after go; None once finished."""
    t1 = v / a
    t2 = t1 + cruise / v
    t3 = t2 + v / b
    if t < 0.0:
        return 0.0
    if t < t1:
        return a * t
    if t < t2:
        return v
    if t < t3:
        return v - b * (t - t2)
    return None


def phase_times(v, a, cruise, b):
    t1 = v / a
    t2 = t1 + cruise / v
    return t1, t2, t2 + v / b


def profile_length(v, a, cruise, b):
    return v * v / (2 * a) + cruise + v * v / (2 * b)


def stop_distance(speed, brake, react):
    return speed * react + speed * speed / (2 * brake)


def stop_point(x, y, vx, vy, brake, react):
    """Where the robot ends up if zeroed now: react-time coast + braking."""
    sp = math.hypot(vx, vy)
    if sp < 1e-6:
        return x, y
    d = stop_distance(sp, brake, react) / sp
    return x + vx * d, y + vy * d


def inside(x, y, zone, margin=0.0):
    xmin, xmax, ymin, ymax = zone
    return xmin + margin <= x <= xmax - margin and ymin + margin <= y <= ymax - margin


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--speed', type=float, required=True, help='cruise speed, m/s')
    p.add_argument('--accel', type=float, required=True, help='speed-up ramp, m/s^2')
    p.add_argument('--brake', type=float, default=2.0, help='planned braking ramp, m/s^2')
    p.add_argument('--cruise', type=float, default=10.0, help='cruise distance, m')
    p.add_argument('--direction', type=int, choices=(1, -1), default=1, help='+1 = body +x, -1 = body -x')
    p.add_argument('--zone', required=True, help='xmin,xmax,ymin,ymax in the Vicon frame, m')
    p.add_argument('--margin', type=float, default=1.0, help='keep-out band inside the zone edge, m')
    p.add_argument('--brake-assumed', type=float, default=2.0,
                   help='decel after a zero command, m/s^2 (measure it; see protocol)')
    p.add_argument('--react', type=float, default=0.15, help='detect + actuate latency for the stop estimate, s')
    p.add_argument('--vicon-topic', default='/rc99/vicon_pose')
    p.add_argument('--cmd-topic', default='/cmd_vel')
    p.add_argument('--deadman-button', type=int, default=7)
    p.add_argument('--rate', type=float, default=100.0)
    p.add_argument('--min-vicon-hz', type=float, default=80.0)
    p.add_argument('--vicon-timeout', type=float, default=0.1)
    p.add_argument('--joy-timeout', type=float, default=0.25)
    p.add_argument('--min-start-v', type=float, default=36.0)
    p.add_argument('--abort-v', type=float, default=33.0)
    p.add_argument('--no-battery-check', action='store_true', help='mock hardware only: it reports NaN volts')
    p.add_argument('--yaw-abort', type=float, default=0.5, help='|yaw rate| limit, rad/s')
    p.add_argument('--lat-abort', type=float, default=1.0, help='cross-track limit, m')
    p.add_argument('--slip-abort', type=float, default=0.15, help='cruise |wheel - Vicon| / speed limit')
    p.add_argument('--arm-hold', type=float, default=1.0, help='deadman hold before go, s')
    p.add_argument('--arm-timeout', type=float, default=60.0)
    p.add_argument('--preflight-s', type=float, default=3.0)
    p.add_argument('--preflight-only', action='store_true')
    p.add_argument('--meta', help='write run metadata JSON here')
    p.add_argument('--label', action='append', default=[], help='k=v stored in the metadata')
    a = p.parse_args(argv)
    a.zone = [float(v) for v in a.zone.split(',')]
    if len(a.zone) != 4 or a.zone[0] >= a.zone[1] or a.zone[2] >= a.zone[3]:
        p.error('--zone must be xmin,xmax,ymin,ymax')
    if min(a.speed, a.accel, a.brake, a.cruise, a.brake_assumed) <= 0:
        p.error('speed, accel, brake, cruise and brake-assumed must be > 0')
    return a


def main(argv=None):
    args = parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist, TwistStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, Joy

    def yaw_of(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    class Runner(Node):
        def __init__(self, a):
            super().__init__('straight_runner')
            self.a = a
            self.pub = self.create_publisher(Twist, a.cmd_topic, 10)
            self.vicon = deque(maxlen=64)  # (t_mono, stamp_s, x, y, yaw)
            self.joy = None                # (t_mono, pressed)
            self.gyro = None               # (t_mono, gz raw)
            self.odom = None               # (t_mono, body vx)
            self.batt = None               # (t_mono, V, I)
            self.gyro_log = None
            self.counts = dict.fromkeys(('vicon', 'joy', 'gyro', 'odom', 'batt'), 0)
            q = qos_profile_sensor_data  # best-effort subscribers match any publisher
            self.create_subscription(PoseWithCovarianceStamped, a.vicon_topic, self.on_vicon, q)
            self.create_subscription(Joy, '/joy', self.on_joy, q)
            self.create_subscription(TwistStamped, '/omni_drive_controller/controlled_cmd', self.on_gyro, q)
            self.create_subscription(Odometry, '/odom', self.on_odom, q)
            self.create_subscription(BatteryState, '/battery_state_broadcaster/battery_state', self.on_batt, q)
            self.meta = {'args': {k: v for k, v in vars(a).items() if k != 'label'},
                         'labels': dict(kv.split('=', 1) for kv in a.label)}

        # --- subscriptions -------------------------------------------------
        def on_vicon(self, m):
            p = m.pose.pose
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.vicon.append((time.monotonic(), st, p.position.x, p.position.y, yaw_of(p.orientation)))
            self.counts['vicon'] += 1

        def on_joy(self, m):
            b = self.a.deadman_button
            self.joy = (time.monotonic(), len(m.buttons) > b and m.buttons[b] == 1)
            self.counts['joy'] += 1

        def on_gyro(self, m):
            self.gyro = (time.monotonic(), m.twist.linear.x)  # linear.x = raw gyro-z
            if self.gyro_log is not None:
                self.gyro_log.append(m.twist.linear.x)
            self.counts['gyro'] += 1

        def on_odom(self, m):
            self.odom = (time.monotonic(), m.twist.twist.linear.x)
            self.counts['odom'] += 1

        def on_batt(self, m):
            self.batt = (time.monotonic(), m.voltage, m.current)
            self.counts['batt'] += 1

        # --- helpers ---------------------------------------------------------
        def send(self, vx):
            t = Twist()
            t.linear.x = float(vx)
            self.pub.publish(t)

        def spin_for(self, secs):
            end = time.monotonic() + secs
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.005)

        def loop(self, step):
            """Call step(now) at --rate until it returns False."""
            period = 1.0 / self.a.rate
            nxt = time.monotonic()
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=max(0.0, nxt - time.monotonic()))
                now = time.monotonic()
                if now < nxt:
                    continue
                nxt += period
                if not step(now):
                    return

        def vel(self):
            """Vicon velocity (vx, vy, yaw rate) over ~50 ms, on Vicon's own clock."""
            if len(self.vicon) < 2:
                return 0.0, 0.0, 0.0
            n = self.vicon[-1]
            o = self.vicon[0]
            for s in reversed(self.vicon):
                if n[1] - s[1] >= 0.05:
                    o = s
                    break
            dt = n[1] - o[1]
            if dt <= 0:
                return 0.0, 0.0, 0.0
            return (n[2] - o[2]) / dt, (n[3] - o[3]) / dt, wrap(n[4] - o[4]) / dt

        def fault(self, now, running, cmd_speed=0.0, cruising=False):
            """Reason string if the run must stop now, else None."""
            a = self.a
            if running:
                if self.joy is None or now - self.joy[0] > a.joy_timeout:
                    return 'deadman: joystick silent'
                if not self.joy[1]:
                    return 'deadman released'
            if not self.vicon or now - self.vicon[-1][0] > a.vicon_timeout:
                return 'vicon: tracking lost'
            _, _, x, y, _ = self.vicon[-1]
            vx, vy, wz = self.vel()
            if not inside(x, y, a.zone):
                return f'geofence: robot at ({x:.2f}, {y:.2f}) outside zone'
            sx, sy = stop_point(x, y, vx, vy, a.brake_assumed, a.react)
            if not inside(sx, sy, a.zone, a.margin):
                return f'geofence: predicted stop ({sx:.2f}, {sy:.2f}) inside the margin'
            if abs(wz) > a.yaw_abort:
                return f'yaw rate {wz:+.2f} rad/s over {a.yaw_abort}'
            if running:
                x0, y0 = self.meta['start'][:2]
                h = self.meta['heading']
                e = -(x - x0) * math.sin(h) + (y - y0) * math.cos(h)
                if abs(e) > a.lat_abort:
                    return f'cross-track {e:+.2f} m over {a.lat_abort}'
                if self.batt and self.batt[1] < a.abort_v:
                    return f'battery {self.batt[1]:.1f} V under {a.abort_v}'
                if cruising and self.odom and cmd_speed > 0.5:
                    # Total ground speed, not along-track: heading drift is not slip.
                    slip = abs(abs(self.odom[1]) - math.hypot(vx, vy)) / cmd_speed
                    if slip > a.slip_abort:
                        return f'wheel/Vicon speed mismatch {slip:.0%}'
            return None

        # --- stages ------------------------------------------------------------
        def preflight(self):
            a = self.a
            self.counts = dict.fromkeys(self.counts, 0)
            self.gyro_log = []
            t0 = time.monotonic()
            self.spin_for(a.preflight_s)
            dur = time.monotonic() - t0
            rates = {k: c / dur for k, c in self.counts.items()}
            gyro, self.gyro_log = self.gyro_log, None
            fails = []
            need = {'vicon': a.min_vicon_hz, 'joy': 10, 'gyro': 100, 'odom': 50, 'batt': 1}
            hint = {'vicon': 'run sub_mqtt with topic_hz:=0.0 (run.sh does this if none is running)',
                    'joy': 'is the pad paired and joy_node running?',
                    'gyro': 'is omni_drive_controller active?',
                    'odom': 'is omni_drive_controller active with publish_odom?',
                    'batt': 'is battery_state_broadcaster active?'}
            for k, m in need.items():
                if rates[k] < m:
                    fails.append(f'{k} at {rates[k]:.0f} Hz, need >= {m:.0f}: {hint[k]}')
            self.meta['preflight'] = {'rates_hz': {k: round(v, 1) for k, v in rates.items()}}
            if fails:
                return fails

            others = self.count_publishers(a.cmd_topic) - 1
            if others:
                fails.append(f'{a.cmd_topic} has {others} other publisher(s): launch bringup with '
                             'use_joy:=false and stop any planner/follower')
            v_batt = self.batt[1]
            if not a.no_battery_check and not v_batt >= a.min_start_v:  # NaN (no reading) fails too
                fails.append(f'battery {v_batt:.1f} V under {a.min_start_v} V start minimum')
            skew = time.time() - self.vicon[-1][1]
            if abs(skew) > 0.05:
                fails.append(f'Vicon stamp is {skew * 1e3:.0f} ms off this clock: check chrony')
            bias = sum(gyro) / len(gyro) if gyro else 0.0
            vx, vy, _ = self.vel()
            if abs(bias) > 0.05 or abs(self.odom[1]) > 0.02 or math.hypot(vx, vy) > 0.05:
                fails.append('robot is not at rest')
            if self.joy[1]:
                fails.append('deadman is held: release it, it arms after preflight')

            _, _, x, y, yaw = self.vicon[-1]
            h = yaw if a.direction > 0 else wrap(yaw + math.pi)
            L = profile_length(a.speed, a.accel, a.cruise, a.brake)
            # Worst case for the live geofence: zeroed at the end of cruise.
            worst = a.speed ** 2 / (2 * a.accel) + a.cruise + stop_distance(a.speed, a.brake_assumed, a.react)
            if not inside(x, y, a.zone, a.margin):
                fails.append(f'start ({x:.2f}, {y:.2f}) is not inside the zone minus margin')
            ex, ey = x + L * math.cos(h), y + L * math.sin(h)
            wx, wy = x + worst * math.cos(h), y + worst * math.sin(h)
            if not inside(ex, ey, a.zone, a.margin):
                fails.append(f'profile ({L:.1f} m) ends at ({ex:.1f}, {ey:.1f}), outside the zone minus margin')
            elif not inside(wx, wy, a.zone, a.margin):
                fails.append(f'the geofence would trip mid-run: an abort at end of cruise stops at '
                             f'({wx:.1f}, {wy:.1f}). Move the start back or raise --brake-assumed once measured')

            self.meta.update(start=[x, y, yaw], heading=h, length=L, gyro_bias=bias,
                             battery_v_start=v_batt, vicon_skew_s=skew)
            self.meta['preflight'].update(passed=not fails, fails=fails)
            return fails

        def arm(self):
            """Zeros until the deadman is held --arm-hold s; False on timeout or fault."""
            a = self.a
            held = [None]
            deadline = time.monotonic() + a.arm_timeout
            self.get_logger().info(f'Preflight OK. Hold deadman (button {a.deadman_button}) '
                                   f'for {a.arm_hold:.1f} s to start.')
            result = [False]

            def step(now):
                self.send(0.0)
                f = self.fault(now, running=False)
                if f:
                    self.meta['abort'] = f'before go: {f}'
                    return False
                fresh = self.joy and now - self.joy[0] <= a.joy_timeout
                if fresh and self.joy[1]:
                    held[0] = held[0] or now
                    if now - held[0] >= a.arm_hold:
                        result[0] = True
                        return False
                else:
                    held[0] = None
                return now < deadline

            self.loop(step)
            return result[0]

        def run(self):
            a = self.a
            t1, t2, t3 = phase_times(a.speed, a.accel, a.cruise, a.brake)
            go = time.monotonic()
            self.meta.update(go_time=self.get_clock().now().nanoseconds * 1e-9, phases=[t1, t2, t3])
            self.get_logger().info(f'GO: {a.speed} m/s at {a.accel} m/s^2, {self.meta["length"]:.1f} m')

            def step(now):
                t = now - go
                v = profile(t, a.speed, a.accel, a.cruise, a.brake)
                if v is None:
                    return False
                f = self.fault(now, True, v, t1 + 0.5 < t < t2)
                if f:
                    self.meta.update(abort=f, abort_offset=t)
                    self.send(0.0)
                    return False
                self.send(a.direction * v)
                return True

            self.loop(step)

        def hold_zero(self, secs):
            end = time.monotonic() + secs
            self.loop(lambda now: (self.send(0.0), now < end)[1])

    # No rclpy SIGINT handler: Ctrl-C must raise here with the context still
    # alive, so the finally block can still publish zeros.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Runner(args)
    code = 0
    try:
        node.send(0.0)
        fails = node.preflight()
        if fails:
            for f in fails:
                node.get_logger().error(f'PREFLIGHT: {f}')
            code = 1
        elif args.preflight_only:
            node.get_logger().info('Preflight OK.')
        elif not node.arm():
            node.get_logger().error(f'Not armed: {node.meta.get("abort", "deadman not held in time")}')
            code = 3
        else:
            node.run()
            if 'abort' in node.meta:
                node.get_logger().error(f'ABORT: {node.meta["abort"]}')
                code = 4
            else:
                node.get_logger().info('Profile complete.')
    except KeyboardInterrupt:
        node.meta['abort'] = 'operator Ctrl-C'
        code = 4
    finally:
        if rclpy.ok():
            node.hold_zero(2.0)
        node.meta['exit_code'] = code
        if args.meta:
            with open(args.meta, 'w') as f:
                json.dump(node.meta, f, indent=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
