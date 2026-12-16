"""Record a waypoint file for pure pursuit by watching the car drive a lap.

Start any controller (wall following is the usual choice), then:

    ros2 run f1tenth_bringup record_waypoints --output my_track.csv --spacing 1.0

A point is saved every `spacing` metres until the car is back where it
started. Rows are written as (map y, map x), the column order the
pure_pursuit packages expect.

A reactive controller hugs one wall and clips corners, and pure pursuit then
cuts inside whatever line it is given. Pass --center-with-map MAP.yaml to
slide every recorded point sideways to the middle of the track before saving.
"""
import argparse
import csv
import math
import sys

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class WaypointRecorder(Node):

    def __init__(self, odom_topic, spacing, lap_radius=1.0):
        super().__init__('waypoint_recorder')
        self.spacing = spacing
        self.lap_radius = lap_radius
        self.points = []
        self.distance = 0.0
        self.done = False
        self._previous = None
        self._away = False
        self.create_subscription(Odometry, odom_topic, self._on_odom, 50)

    def _on_odom(self, msg):
        if self.done:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self._previous is None:
            self._previous = (x, y)
            self.points.append((x, y))
            return
        self.distance += math.hypot(x - self._previous[0], y - self._previous[1])
        self._previous = (x, y)

        start_x, start_y = self.points[0]
        from_start = math.hypot(x - start_x, y - start_y)
        if from_start > 3.0 * self.lap_radius:
            self._away = True
        if self._away and from_start < self.lap_radius:
            self.done = True
            return
        last_x, last_y = self.points[-1]
        if math.hypot(x - last_x, y - last_y) >= self.spacing:
            self.points.append((x, y))


def center_points(points, track, reach=1.0, step=0.05):
    """Move each (x, y) point along the path normal to where the walls are furthest.

    `track` is a f1tenth_bringup.track_map.TrackMap. The search goes `reach`
    metres either side; ties go to the candidate nearest the original point.
    """
    centered = []
    count = len(points)
    for i, (x, y) in enumerate(points):
        prev_x, prev_y = points[i - 1]
        next_x, next_y = points[(i + 1) % count]
        heading = math.atan2(next_y - prev_y, next_x - prev_x)
        normal_x, normal_y = -math.sin(heading), math.cos(heading)
        best = (track.clearance(x, y), 0.0)
        steps = int(round(reach / step))
        for k in range(-steps, steps + 1):
            offset = k * step
            clearance = track.clearance(x + offset * normal_x, y + offset * normal_y)
            if clearance <= 0.0:
                continue
            if clearance > best[0] + 1e-9 or (
                    abs(clearance - best[0]) <= 1e-9 and abs(offset) < abs(best[1])):
                best = (clearance, offset)
        centered.append((x + best[1] * normal_x, y + best[1] * normal_y))
    return centered


def write_waypoints(path, points):
    """Write (x, y) map points in the (y, x) column order pure pursuit reads."""
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        for x, y in points:
            writer.writerow([repr(float(y)), repr(float(x))])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--output', required=True, help='CSV file to write')
    parser.add_argument('--spacing', type=float, default=1.0, help='metres between points')
    parser.add_argument('--odom-topic', default='/ego_racecar/odom')
    parser.add_argument(
        '--center-with-map', metavar='MAP.yaml', default=None,
        help='slide each point to the middle of the track using this map')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])

    rclpy.init()
    recorder = WaypointRecorder(args.odom_topic, args.spacing)
    try:
        while rclpy.ok() and not recorder.done:
            rclpy.spin_once(recorder, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        points = list(recorder.points)
        recorder.destroy_node()
        rclpy.shutdown()
    if len(points) < 3:
        print('not enough movement to record a track', file=sys.stderr)
        return 1
    if args.center_with_map:
        from f1tenth_bringup.track_map import TrackMap
        points = center_points(points, TrackMap(args.center_with_map))
    write_waypoints(args.output, points)
    print(f'wrote {len(points)} waypoints over {recorder.distance:.1f} m to {args.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
