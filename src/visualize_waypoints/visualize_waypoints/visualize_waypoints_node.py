#!/usr/bin/env python3

# Copyright 2026 Alec Dino
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.


import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
import numpy as np
import csv
from math import ceil, sqrt
from visualization_msgs.msg import Marker


def build_waypoints(csv_path, wp_per_meter):
    # Mirrors the same function in pure_pursuit_node.py. Both nodes need this
    # logic but live in separate ROS2 packages, so the function is duplicated
    # here. A shared utility package would be the proper long-term fix.
    raw = []
    with open(csv_path) as f:
        reader = csv.reader(f, quoting=csv.QUOTE_NONNUMERIC)
        for row in reader:
            raw.append(row)

    built = []
    # range(-1, len-1) starts at -1 so raw[-1] (the last point) is paired with
    # raw[0] (the first point), closing the loop for a circuit track.
    for i in range(-1, len(raw) - 1):
        x_len = abs(raw[i][0] - raw[i + 1][0])
        y_len = abs(raw[i][1] - raw[i + 1][1])
        dist = sqrt(x_len ** 2 + y_len ** 2)
        interp = np.linspace(raw[i], raw[i + 1],
                             num=int(ceil(dist * wp_per_meter)),
                             endpoint=False)
        for pt in interp:
            built.append([pt[0], pt[1]])
    return built


class VisualizeWaypoints(Node):
    def __init__(self):
        super().__init__('visualize_waypoints_node')

        self.declare_parameter('wp_per_meter', 10)
        # Replaces the fragile getcwd() + string-search path detection. The
        # launch file computes an absolute path and passes it here so the node
        # works regardless of the working directory at launch time.
        self.declare_parameter('waypoints_path', '')

        self.wp_per_meter = self.get_parameter('wp_per_meter').value
        wp_path = self.get_parameter('waypoints_path').value

        self.publisher_ = self.create_publisher(Marker, 'way_point', 10)

        self.built_waypoints = build_waypoints(wp_path, self.wp_per_meter)

        # Publish all waypoint markers on a 1-second timer instead of the
        # original while True loop. The while True ran inside __init__, which
        # blocked the constructor and prevented rclpy.spin() from ever being
        # reached — meaning the node could never receive ROS events or respond
        # to shutdown. The timer lets spin() run normally.
        # Re-publishing every second also handles RViz restarts gracefully since
        # markers with lifetime=0 don't persist across RViz sessions.
        self.marker_timer = self.create_timer(1.0, self.show_waypoints)

    def show_waypoints(self):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.type = marker.SPHERE
        marker.action = marker.ADD
        marker.lifetime = Duration(nanoseconds=0).to_msg()
        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.scale.z = 0.1
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.pose.position.z = 0.0
        for i, wp in enumerate(self.built_waypoints):
            marker.id = i
            # x and y are swapped to match the track's coordinate convention
            # (physical x → ROS y, physical y → ROS x).
            marker.pose.position.x = wp[1]
            marker.pose.position.y = wp[0]
            self.publisher_.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    print("Visualize Waypoints Initialized")
    node = VisualizeWaypoints()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
