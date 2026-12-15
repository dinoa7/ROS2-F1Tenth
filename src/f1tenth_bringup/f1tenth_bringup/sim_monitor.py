"""Watch a simulator run and report what the car did.

Subscribes to odometry and records distance driven, speed, clearance to the
walls (from the map, not from the simulator) and lap completion. Used as a
library by the tests and as a command line tool:

    ros2 run f1tenth_bringup sim_monitor --laps 1 --timeout 120

Exit code 0 means the goal was reached without touching a wall.
"""
import argparse
from dataclasses import asdict, dataclass, field
import json
import math
import sys
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

from f1tenth_bringup.track_map import TrackMap

DEFAULT_MAP_YAML = '/sim_ws/src/f1tenth_gym_ros/maps/levine.yaml'


@dataclass
class RunResult:
    laps: int = 0
    lap_times: list = field(default_factory=list)
    distance: float = 0.0
    duration: float = 0.0
    max_speed: float = 0.0
    final_speed: float = 0.0
    min_clearance: float = float('inf')
    min_clearance_pose: tuple = (0.0, 0.0, 0.0)
    collided: bool = False
    stalled: bool = False
    odom_messages: int = 0
    final_pose: tuple = (0.0, 0.0, 0.0)
    reason: str = ''

    def to_json(self):
        data = asdict(self)
        if math.isinf(data['min_clearance']):
            data['min_clearance'] = None
        return json.dumps(data)


class SimMonitor(Node):
    """Accumulates a RunResult from the odometry stream."""

    def __init__(self, map_yaml=DEFAULT_MAP_YAML, odom_topic='/ego_racecar/odom',
                 lap_radius=1.5, min_lap_distance=20.0, collision_clearance=0.02):
        super().__init__('sim_monitor')
        self.track = TrackMap(map_yaml)
        self.result = RunResult()
        self.lap_radius = lap_radius
        self.min_lap_distance = min_lap_distance
        self.collision_clearance = collision_clearance
        self._start = None
        self._previous = None
        self._lap_start_time = None
        self._lap_start_distance = 0.0
        self._away = False
        self._last_moving = None
        self.create_subscription(Odometry, odom_topic, self._on_odom, 50)

    def _on_odom(self, msg):
        now = time.monotonic()
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x, y = position.x, position.y
        speed = msg.twist.twist.linear.x
        result = self.result
        result.odom_messages += 1
        result.final_pose = (x, y, yaw)
        result.final_speed = speed
        result.max_speed = max(result.max_speed, abs(speed))

        if self._start is None:
            self._start = (x, y)
            self._previous = (x, y)
            self._lap_start_time = now
            self._first_time = now
            self._last_moving = now
        result.duration = now - self._first_time
        result.distance += math.hypot(x - self._previous[0], y - self._previous[1])
        self._previous = (x, y)

        clearance = self.track.footprint_clearance(x, y, yaw)
        if clearance < result.min_clearance:
            result.min_clearance = clearance
            result.min_clearance_pose = (round(x, 2), round(y, 2), round(yaw, 2))
        if clearance <= self.collision_clearance:
            result.collided = True

        # A lap is: get well away from the start, then come back to it after
        # covering a sensible distance. Robust to where on the track we began.
        from_start = math.hypot(x - self._start[0], y - self._start[1])
        lap_distance = result.distance - self._lap_start_distance
        if from_start > 3.0 * self.lap_radius:
            self._away = True
        if self._away and from_start < self.lap_radius and lap_distance > self.min_lap_distance:
            result.laps += 1
            result.lap_times.append(round(now - self._lap_start_time, 2))
            self._lap_start_time = now
            self._lap_start_distance = result.distance
            self._away = False

        if abs(speed) > 0.05:
            self._last_moving = now
        # Stalled = moved off the line at some point, then sat still for 3 s.
        result.stalled = result.distance > 0.5 and (now - self._last_moving) > 3.0


def run(goal, timeout, map_yaml=DEFAULT_MAP_YAML, odom_topic='/ego_racecar/odom',
        stop_on_collision=True, stop_on_stall=True, node=None):
    """Spin a monitor until `goal(result)` is true or something ends the run.

    `goal` is a callable taking the live RunResult. rclpy must be initialised.
    """
    monitor = node or SimMonitor(map_yaml=map_yaml, odom_topic=odom_topic)
    deadline = time.monotonic() + timeout
    result = monitor.result
    try:
        while rclpy.ok():
            rclpy.spin_once(monitor, timeout_sec=0.1)
            if goal(result):
                result.reason = 'goal reached'
                break
            if stop_on_collision and result.collided:
                result.reason = 'collision'
                break
            if stop_on_stall and result.stalled:
                result.reason = 'stalled'
                break
            if time.monotonic() > deadline:
                result.reason = 'timeout'
                break
    finally:
        if node is None:
            monitor.destroy_node()
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--laps', type=int, default=1, help='laps to wait for')
    parser.add_argument('--timeout', type=float, default=120.0, help='seconds')
    parser.add_argument('--map-yaml', default=DEFAULT_MAP_YAML)
    parser.add_argument('--odom-topic', default='/ego_racecar/odom')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])

    rclpy.init()
    try:
        result = run(lambda r: r.laps >= args.laps, args.timeout,
                     map_yaml=args.map_yaml, odom_topic=args.odom_topic)
    finally:
        rclpy.shutdown()
    print(result.to_json())
    return 0 if result.reason == 'goal reached' and not result.collided else 1


if __name__ == '__main__':
    sys.exit(main())
