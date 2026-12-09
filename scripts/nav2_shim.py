"""Nav2 action servers backed by wp_follower, so a stock nav2_bt_navigator can drive it.

    compute_path_to_pose  (nav2_msgs/ComputePathToPose)  one plan: grid_planner route + spline, avoiding Vicon obstacles
                          (the path is also published latched on /global_plan)
    follow_path           (nav2_msgs/FollowPath)         executes THAT plan (the timed trajectory), no replanning

Planning and following stay in WaypointFollowerNode (plan() / start() / _on_done_cb); this
is only the action plumbing. A path that did not come from compute_path_to_pose here is
not followed as given: the follower plans to its last pose instead (logged).
Needs a MultiThreadedExecutor: the execute callbacks block until the motion ends.
"""
import math
import threading
import time

import numpy as np
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _dur(s: float) -> Duration:
    return Duration(sec=int(s), nanosec=int((s % 1) * 1e9))


class Nav2Shim:
    def __init__(self, node):
        self.n, self.plan_end, self.done, self.outcome = node, None, threading.Event(), (False, '')
        g = ReentrantCallbackGroup()
        kw = dict(callback_group=g, goal_callback=lambda _: GoalResponse.ACCEPT,
                  cancel_callback=lambda _: CancelResponse.ACCEPT)
        self._pub_plan = node.create_publisher(Path, '/global_plan', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._s1 = ActionServer(node, ComputePathToPose, 'compute_path_to_pose', self.compute, **kw)
        self._s2 = ActionServer(node, FollowPath, 'follow_path', self.follow, **kw)
        prev = node._on_done_cb
        node._on_done_cb = lambda ok, why: (self._finished(ok, why), prev(ok, why))
        node.get_logger().info('nav2: serving compute_path_to_pose and follow_path')

    def _finished(self, ok, why):
        self.outcome = (ok, why)
        self.done.set()

    def _path(self, traj) -> Path:
        _, P, _, _ = traj.grid(0.05)
        out = Path()
        out.header.frame_id, out.header.stamp = self.n._plan_frame, self.n.get_clock().now().to_msg()
        for x, y, yaw in P[:, :3]:
            ps = PoseStamped()
            ps.header = out.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            out.poses.append(ps)
        return out

    def compute(self, gh):
        n, req, res = self.n, gh.request, ComputePathToPose.Result()
        t0, g = time.monotonic(), gh.request.goal
        if g.header.frame_id not in ('', n._plan_frame):
            n.get_logger().warn(f'compute_path_to_pose: goal frame {g.header.frame_id!r} != {n._plan_frame!r}')
            gh.abort()
            return res
        s = (req.start.pose.position.x, req.start.pose.position.y, _yaw(req.start.pose.orientation)) \
            if req.use_start else n.pose
        if s is None or n.is_running or not n.plan([s, (g.pose.position.x, g.pose.position.y, _yaw(g.pose.orientation))]):
            gh.abort()
            return res
        with n._path_lock:
            traj = n._traj
        res.path = self._path(traj)
        self.plan_end = (g.pose.position.x, g.pose.position.y, len(res.path.poses))
        res.planning_time = _dur(time.monotonic() - t0)
        self._pub_plan.publish(res.path)                 # latched, for RViz
        gh.succeed()
        return res

    def follow(self, gh):
        n, res = self.n, FollowPath.Result()
        poses = gh.request.path.poses
        if not poses or n.is_running:
            gh.abort()
            return res
        end = poses[-1].pose
        if self.plan_end is None or math.hypot(end.position.x - self.plan_end[0], end.position.y - self.plan_end[1]) > 0.02 \
                or len(poses) != self.plan_end[2]:
            n.get_logger().warn('follow_path: not our plan; planning to its last pose instead')
            pose = n.pose
            if pose is None or not n.plan([pose, (end.position.x, end.position.y, _yaw(end.orientation))]):
                gh.abort()
                return res
        self.done.clear()
        n.start()
        fb = FollowPath.Feedback()
        while not self.done.wait(0.05):
            if gh.is_cancel_requested:
                n.stop()
                gh.canceled()
                return res
            p = n.pose
            if p is not None:
                fb.distance_to_goal = float(math.hypot(end.position.x - p[0], end.position.y - p[1]))
                fb.speed = float(np.hypot(*n._last_vw[:2])) if getattr(n, '_last_vw', None) else 0.0
                gh.publish_feedback(fb)
        (gh.succeed if self.outcome[0] else gh.abort)()
        return res
