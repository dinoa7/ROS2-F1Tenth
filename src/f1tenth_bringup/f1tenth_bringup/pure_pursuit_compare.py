"""Run the Python and C++ pure pursuit controllers on identical inputs.

Two uses:

* parity: prove the C++ port makes the same decision as the original Python
  node for every pose (test/test_pure_pursuit_parity.py);
* benchmark: measure how long each takes (see pure_pursuit_benchmark.py).

The Python side is the real node class from the pure_pursuit package with
only its publisher swapped for a recorder. The C++ side is the
pure_pursuit_replay tool, which links the same header the C++ node uses.
"""
import csv
from dataclasses import dataclass
import math
import os
import random
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix


@dataclass(frozen=True)
class Params:
    min_speed: float = 1.5
    max_speed: float = 3.0
    min_look_ahead: float = 1.0
    max_look_ahead: float = 1.5
    wp_per_meter: int = 10
    max_turn_deg: float = 24.0

    def as_cli(self):
        return [repr(self.min_speed), repr(self.max_speed), repr(self.min_look_ahead),
                repr(self.max_look_ahead), str(self.wp_per_meter), repr(self.max_turn_deg)]

    def as_ros_args(self, waypoints_path):
        values = {
            'min_speed': self.min_speed, 'max_speed': self.max_speed,
            'min_look_ahead': self.min_look_ahead, 'max_look_ahead': self.max_look_ahead,
            'wp_per_meter': self.wp_per_meter, 'max_turn_deg': self.max_turn_deg,
            'waypoints_path': waypoints_path,
        }
        args = ['--ros-args']
        for name, value in values.items():
            args += ['-p', f'{name}:={value}']
        return args


def load_raw_waypoints(path):
    """Rows of (map y, map x), as stored."""
    with open(path) as f:
        return [tuple(row) for row in csv.reader(f, quoting=csv.QUOTE_NONNUMERIC) if row]


def make_poses(waypoints_path, count=2000, step=0.06, seed=7,
               lateral_noise=0.3, heading_noise=0.25):
    """Poses (x, y, qz, qw) of a car driving the track imperfectly.

    Walks the closed polyline `step` metres at a time (3 m/s at 50 Hz) and
    adds bounded random lateral and heading error, so the replay exercises
    left and right corrections, every speed tier and the index wrap-around.
    Seeded, so every run and both implementations see the same poses.
    """
    raw = load_raw_waypoints(waypoints_path)
    points = [(x, y) for y, x in raw]  # to ordinary (x, y)
    rng = random.Random(seed)
    poses = []
    segment = 0
    along = 0.0
    while len(poses) < count:
        ax, ay = points[segment % len(points)]
        bx, by = points[(segment + 1) % len(points)]
        length = math.hypot(bx - ax, by - ay)
        if length < 1e-9 or along >= length:
            along -= length
            segment += 1
            continue
        heading = math.atan2(by - ay, bx - ax)
        t = along / length
        offset = rng.uniform(-lateral_noise, lateral_noise)
        x = ax + t * (bx - ax) - offset * math.sin(heading)
        y = ay + t * (by - ay) + offset * math.cos(heading)
        yaw = heading + rng.uniform(-heading_noise, heading_noise)
        poses.append((x, y, math.sin(yaw / 2.0), math.cos(yaw / 2.0)))
        along += step
    return poses


def write_poses(path, poses):
    with open(path, 'w') as f:
        for pose in poses:
            f.write(','.join(repr(v) for v in pose) + '\n')


def replay_binary():
    return os.path.join(
        get_package_prefix('pure_pursuit_cpp'), 'lib', 'pure_pursuit_cpp', 'pure_pursuit_replay')


def run_cpp(waypoints_path, poses, params=Params()):
    """Returns [(steering, speed, waypoint_index), ...] from the C++ core."""
    with tempfile.TemporaryDirectory() as tmp:
        pose_file = os.path.join(tmp, 'poses.csv')
        write_poses(pose_file, poses)
        output = subprocess.run(
            [replay_binary(), waypoints_path, pose_file] + params.as_cli(),
            check=True, capture_output=True, text=True).stdout
    results = []
    for line in output.splitlines():
        steering, speed, index = line.split(',')
        results.append((float(steering), float(speed), int(index)))
    return results


def time_cpp(waypoints_path, poses, params=Params(), repeats=20):
    """Per-pose callback times in nanoseconds from the C++ core."""
    with tempfile.TemporaryDirectory() as tmp:
        pose_file = os.path.join(tmp, 'poses.csv')
        write_poses(pose_file, poses)
        output = subprocess.run(
            [replay_binary(), waypoints_path, pose_file] + params.as_cli()
            + ['--bench', str(repeats)],
            check=True, capture_output=True, text=True).stdout
    return [int(line) for line in output.splitlines()]


class PythonReplay:
    """The original Python node, driven directly instead of through DDS.

    rclpy must not be initialised yet: the node reads its parameters from the
    global arguments, so this class initialises rclpy itself.
    """

    def __init__(self, waypoints_path, params=Params()):
        import rclpy
        from pure_pursuit.pure_pursuit_node import PurePursuit

        self._rclpy = rclpy
        rclpy.init(args=params.as_ros_args(waypoints_path))
        self._node_class = PurePursuit
        self.node = None
        self.sent = []
        self.reset()

    def reset(self):
        """Fresh node, as if it had just been launched."""
        if self.node is not None:
            self.node.destroy_node()
        self.node = self._node_class()
        self.sent = []
        # Keep everything the callback does except the DDS write.
        self.node.publisher_.publish = self.sent.append
        self.node.get_logger().set_level(self._rclpy.logging.LoggingSeverity.WARN)

    @staticmethod
    def _message(pose):
        from nav_msgs.msg import Odometry
        msg = Odometry()
        msg.pose.pose.position.x = pose[0]
        msg.pose.pose.position.y = pose[1]
        msg.pose.pose.orientation.z = pose[2]
        msg.pose.pose.orientation.w = pose[3]
        return msg

    def run(self, poses):
        """Returns [(steering, speed, waypoint_index), ...]."""
        results = []
        for pose in poses:
            self.node.pf_callback(self._message(pose))
            drive = self.sent[-1].drive
            results.append((drive.steering_angle, drive.speed, self.node.current_wp_index))
        return results

    def time(self, poses, repeats=20):
        """Per-pose callback times in nanoseconds."""
        messages = [self._message(pose) for pose in poses]
        times = []
        for _ in range(repeats):
            self.reset()
            callback = self.node.pf_callback
            for msg in messages:
                start = time.perf_counter_ns()
                callback(msg)
                times.append(time.perf_counter_ns() - start)
        return times

    def close(self):
        self.node.destroy_node()
        self._rclpy.shutdown()
