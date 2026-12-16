"""Watch two cars race and report what happened between them.

Used by the overtaking tests. Everything is judged from odometry and the map,
independently of the controllers: who is ahead and by how much, the smallest
gap between the two car bodies, and how close each came to a wall.
"""
from dataclasses import asdict, dataclass
import json
import math
import time

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node

from f1tenth_bringup.track_map import BODY_CENTER_OFFSET, CAR_LENGTH, CAR_WIDTH, TrackMap


def body_corners(x, y, yaw):
    """The four corners of a car's body for an odometry pose, counter-clockwise."""
    c, s = math.cos(yaw), math.sin(yaw)
    corners = []
    for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        fx = BODY_CENTER_OFFSET + dx * CAR_LENGTH / 2.0
        fy = dy * CAR_WIDTH / 2.0
        corners.append((x + fx * c - fy * s, y + fx * s + fy * c))
    return np.array(corners)


def _point_segment(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * ab)))


def _inside(p, polygon):
    signs = []
    for i in range(len(polygon)):
        a, b = polygon[i], polygon[(i + 1) % len(polygon)]
        signs.append((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= 0.0)
    return all(signs)


def body_gap(pose_a, pose_b):
    """Smallest distance between two car bodies in metres. 0 if they overlap."""
    a, b = body_corners(*pose_a), body_corners(*pose_b)
    if any(_inside(p, b) for p in a) or any(_inside(p, a) for p in b):
        return 0.0
    best = float('inf')
    for first, second in ((a, b), (b, a)):
        for p in first:
            for i in range(4):
                best = min(best, _point_segment(p, second[i], second[(i + 1) % 4]))
    return best


class LineProgress:
    """Distance driven along a closed line, counted across laps."""

    def __init__(self, points):
        self.points = np.asarray(points, dtype=float)[:, :2]
        segment = np.linalg.norm(np.roll(self.points, -1, axis=0) - self.points, axis=1)
        self.arc = np.concatenate(([0.0], np.cumsum(segment)[:-1]))
        self.length = float(segment.sum())
        self.total = None
        self._s = 0.0

    def update(self, x, y):
        s = self.arc[int(np.argmin(np.hypot(self.points[:, 0] - x, self.points[:, 1] - y)))]
        if self.total is None:
            self.total = s
        else:
            step = s - self._s
            if step < -0.5 * self.length:
                step += self.length
            elif step > 0.5 * self.length:
                step -= self.length
            self.total += step
        self._s = s
        return self.total


@dataclass
class DuelResult:
    lead_start: float = 0.0        # m, ego's lead when the run began (negative = behind)
    lead: float = 0.0              # m, ego's lead now
    lead_min: float = float('inf')
    min_body_gap: float = float('inf')   # m, closest the two bodies came
    min_body_gap_lead: float = 0.0       # ego's lead at that moment
    ego_min_wall: float = float('inf')
    opponent_min_wall: float = float('inf')
    ego_distance: float = 0.0
    ego_max_speed: float = 0.0
    contact: bool = False          # the two cars touched
    wall_contact: bool = False     # either car touched a wall
    duration: float = 0.0
    ego_pose: tuple = (0.0, 0.0, 0.0)
    opponent_pose: tuple = (0.0, 0.0, 0.0)
    reason: str = ''

    def to_json(self):
        return json.dumps({
            k: (None if isinstance(v, float) and math.isinf(v) else v)
            for k, v in asdict(self).items()})


class DuelMonitor(Node):

    def __init__(self, map_yaml, line, ego_topic='/ego_racecar/odom',
                 opponent_topic='/opp_racecar/odom', touch=0.02):
        super().__init__('duel_monitor')
        self.track = TrackMap(map_yaml)
        self.result = DuelResult()
        self.touch = touch
        self._ego_progress = LineProgress(line)
        self._opponent_progress = LineProgress(line)
        self._length = self._ego_progress.length
        self._ego = None
        self._opponent = None
        self._first = None
        self._previous = None
        self._started = False
        self.create_subscription(Odometry, ego_topic, self._on_ego, 50)
        self.create_subscription(Odometry, opponent_topic, self._on_opponent, 50)

    @staticmethod
    def _pose(msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return msg.pose.pose.position.x, msg.pose.pose.position.y, yaw

    def _on_opponent(self, msg):
        self._opponent = self._pose(msg)
        self._opponent_total = self._opponent_progress.update(*self._opponent[:2])
        wall = self.track.footprint_clearance(*self._opponent)
        self.result.opponent_min_wall = min(self.result.opponent_min_wall, wall)
        if wall <= self.touch:
            self.result.wall_contact = True

    def _on_ego(self, msg):
        if self._opponent is None:
            return
        now = time.monotonic()
        result = self.result
        self._ego = self._pose(msg)
        ego_total = self._ego_progress.update(*self._ego[:2])
        lead = ego_total - self._opponent_total
        if not self._started:
            # Put the starting lead in (-length/2, length/2].
            self._wrap = -self._length * round(lead / self._length)
            self._started = True
            self._first = now
            self._previous = self._ego
            result.lead_start = lead + self._wrap
        result.lead = lead + self._wrap
        result.lead_min = min(result.lead_min, result.lead)
        result.duration = now - self._first
        result.ego_distance += math.hypot(
            self._ego[0] - self._previous[0], self._ego[1] - self._previous[1])
        self._previous = self._ego
        result.ego_max_speed = max(result.ego_max_speed, abs(msg.twist.twist.linear.x))
        result.ego_pose = tuple(round(v, 3) for v in self._ego)
        result.opponent_pose = tuple(round(v, 3) for v in self._opponent)

        gap = body_gap(self._ego, self._opponent)
        if gap < result.min_body_gap:
            result.min_body_gap = gap
            result.min_body_gap_lead = result.lead
        if gap <= self.touch:
            result.contact = True
        wall = self.track.footprint_clearance(*self._ego)
        result.ego_min_wall = min(result.ego_min_wall, wall)
        if wall <= self.touch:
            result.wall_contact = True


def run(goal, timeout, map_yaml, line, stop_on_contact=True):
    """Spin a DuelMonitor until `goal(result)` is true, there is contact, or time is up."""
    monitor = DuelMonitor(map_yaml, line)
    result = monitor.result
    deadline = time.monotonic() + timeout
    try:
        while rclpy.ok():
            rclpy.spin_once(monitor, timeout_sec=0.1)
            if goal(result):
                result.reason = 'goal reached'
                break
            if stop_on_contact and (result.contact or result.wall_contact):
                result.reason = 'contact'
                break
            if time.monotonic() > deadline:
                result.reason = 'timeout'
                break
    finally:
        monitor.destroy_node()
    return result
