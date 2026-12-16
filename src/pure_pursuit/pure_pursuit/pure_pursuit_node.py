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
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
from math import radians, degrees, atan2, ceil, sin, cos, sqrt


def build_waypoints(csv_path, wp_per_meter):
    # Extracted from the class so the same logic can live in visualize_waypoints_node
    # without duplicating it. A proper long-term fix is a shared ROS2 utility package.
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


class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')

        # --- Parameters ---
        self.declare_parameter('DEBUG', 0)
        self.declare_parameter('show_wp', 0)
        self.declare_parameter('min_speed', 1.0)
        self.declare_parameter('max_speed', 1.0)
        self.declare_parameter('min_look_ahead', 1.0)
        self.declare_parameter('max_look_ahead', 1.0)
        self.declare_parameter('wp_per_meter', 10)
        # max_turn_deg is the physical steering limit in degrees. Keeping it as
        # a parameter avoids a source-code edit when tuning for different hardware.
        self.declare_parameter('max_turn_deg', 20.0)
        # Replaces the fragile getcwd() + string-search path detection. The
        # launch file computes an absolute path and passes it here, so the node
        # works regardless of the working directory at launch time.
        self.declare_parameter('waypoints_path', '')
        # Topic is a parameter so it can be switched between the particle-filter
        # odometry and the simulator odometry without editing source code.
        self.declare_parameter('odom_topic', '/pf/pose/odom')

        self.DEBUG = bool(self.get_parameter('DEBUG').value)
        self.show_wp = bool(self.get_parameter('show_wp').value)
        self.min_speed = self.get_parameter('min_speed').value
        self.max_speed = self.get_parameter('max_speed').value
        self.min_look_ahead = self.get_parameter('min_look_ahead').value
        self.max_look_ahead = self.get_parameter('max_look_ahead').value
        self.wp_per_meter = self.get_parameter('wp_per_meter').value
        self.max_turn_rad = radians(self.get_parameter('max_turn_deg').value)
        wp_path = self.get_parameter('waypoints_path').value
        odom_topic = self.get_parameter('odom_topic').value

        # --- State ---
        self.adjusted_look_ahead = self.min_look_ahead
        # bool instead of int 0/1 so intent is clear
        self.initial_waypoint_set = False
        self.current_wp_index = 0

        # --- Build waypoints ---
        self.built_waypoints = build_waypoints(wp_path, self.wp_per_meter)
        self.len_built_waypoints = len(self.built_waypoints)

        # --- Publishers / Subscribers ---
        self.publisher_ = self.create_publisher(AckermannDriveStamped, 'drive', 10)
        self.publisher_wp_ = self.create_publisher(Marker, 'current_way_point', 10)

        # Stored as an instance variable to prevent Python's GC from destroying
        # the subscription object. (The original comment said "prevent unused variable
        # warning", but Python doesn't warn about unused instance attributes — GC is
        # the real reason to keep this reference.)
        self.sub_odom = self.create_subscription(
            Odometry, odom_topic, self.pf_callback, 10)

    def show_waypoints(self):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.type = marker.SPHERE
        marker.action = marker.ADD
        marker.lifetime = Duration(nanoseconds=0).to_msg()
        marker.scale.x = 0.15
        marker.scale.y = 0.15
        marker.scale.z = 0.15
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.pose.position.z = 0.0
        marker.id = 0
        marker.pose.position.x = self.built_waypoints[self.current_wp_index][1]
        marker.pose.position.y = self.built_waypoints[self.current_wp_index][0]
        self.publisher_wp_.publish(marker)

    def initial_waypoint(self, angle_deg, car_pos_x, car_pos_y):
        initial_wp = 0
        max_ahead = 0.0
        for wp in range(self.len_built_waypoints):
            temp_x, temp_y = self.rotate_waypoint(angle_deg, car_pos_x, car_pos_y, wp)
            if temp_y > 0:  # only consider waypoints in front of the car
                temp_dist_sq = temp_x ** 2 + temp_y ** 2
                if temp_dist_sq <= self.adjusted_look_ahead ** 2:
                    temp_dist = sqrt(temp_dist_sq)
                    if temp_dist > max_ahead:
                        max_ahead = temp_dist
                        initial_wp = wp
        self.current_wp_index = initial_wp
        self.get_logger().info('Initialization Complete!')

    def check_next_waypoint(self, angle_deg, car_pos_x, car_pos_y):
        # Returns the car-frame (rotated_x, rotated_y) of the chosen waypoint so
        # pf_callback doesn't need to call rotate_waypoint a second time for the
        # same index. Initialized to the current waypoint as a safe fallback.
        selected_rotated = self.rotate_waypoint(
            angle_deg, car_pos_x, car_pos_y, self.current_wp_index)
        temp_next_wp = self.current_wp_index
        max_ahead = 0.0
        count = 0

        while count < self.len_built_waypoints - 1:
            # Modulo wraps the index back to 0 at the end of the circuit,
            # replacing the original if/else branch.
            temp_next_wp = (temp_next_wp + 1) % self.len_built_waypoints
            temp_x, temp_y = self.rotate_waypoint(
                angle_deg, car_pos_x, car_pos_y, temp_next_wp)

            if temp_y > 0:  # only consider waypoints in front of the car
                temp_dist_sq = temp_x ** 2 + temp_y ** 2
                if temp_dist_sq <= self.adjusted_look_ahead ** 2:
                    temp_dist = sqrt(temp_dist_sq)
                    if temp_dist > max_ahead:
                        max_ahead = temp_dist
                        self.current_wp_index = temp_next_wp
                        selected_rotated = (temp_x, temp_y)
                else:
                    # First waypoint beyond look-ahead distance: stop scanning.
                    break
            count += 1

        if self.show_wp:
            self.show_waypoints()

        return selected_rotated

    def rotate_waypoint(self, angle_deg, car_pos_x, car_pos_y, wp_index):
        # Translate waypoint into car-relative coordinates, then rotate by the
        # car's heading so +y is straight ahead and +x is left of the car.
        wp_x = self.built_waypoints[wp_index][0] - car_pos_x
        wp_y = self.built_waypoints[wp_index][1] - car_pos_y
        sin_a = sin(radians(angle_deg))
        cos_a = cos(radians(angle_deg))
        # rotated_x is negated because rightward offsets are negative in this
        # track's coordinate convention.
        rotated_x = -((cos_a * wp_x) - (sin_a * wp_y))
        rotated_y = (sin_a * wp_x) + (cos_a * wp_y)
        return rotated_x, rotated_y

    def turn_angle(self, rotated_x, rotated_y):
        D2 = rotated_x ** 2 + rotated_y ** 2  # L^2 (squared lookahead distance)
        # Pure pursuit curvature: κ = 2x / L^2, where x is the lateral offset in
        # car frame. (Original comment incorrectly said "2|y|/L^2"; the variable
        # is rotated_x, the lateral axis, not rotated_y.)
        angle_deg = degrees((2 * rotated_x) / D2)
        if self.DEBUG:
            self.get_logger().info(f'angle: {angle_deg:.2f} deg')

        # Clamp to ±40 degrees then normalise to [-1, 1]. 0.025 == 1/40.
        soft_angle = max(min(angle_deg, 40.0), -40.0) * 0.025
        steer_angle = soft_angle * self.max_turn_rad

        # Speed and look-ahead distance scale with turn sharpness.
        # Thresholds compared in radians to avoid redundant degree conversions.
        if abs(steer_angle) >= radians(10):
            velocity = self.min_speed
            self.adjusted_look_ahead = self.min_look_ahead
        elif abs(steer_angle) >= radians(5):
            velocity = (self.min_speed + self.max_speed) / 2.0
            self.adjusted_look_ahead = (self.min_look_ahead + self.max_look_ahead) / 2.0
        else:
            velocity = self.max_speed
            self.adjusted_look_ahead = self.max_look_ahead

        drive_msg = AckermannDriveStamped()
        drive_msg.drive.speed = velocity
        drive_msg.drive.steering_angle = -steer_angle
        self.publisher_.publish(drive_msg)

    def pf_callback(self, pf_msg):
        # x and y are intentionally swapped: the car's physical x-axis maps to
        # ROS y in this track's coordinate convention.
        z = pf_msg.pose.pose.orientation.z
        w = pf_msg.pose.pose.orientation.w
        # Yaw from quaternion z/w components (valid for 2-D planar rotation).
        ang = degrees(atan2(2 * w * z, 1 - 2 * z * z))
        car_pos_x = pf_msg.pose.pose.position.y
        car_pos_y = pf_msg.pose.pose.position.x

        if not self.initial_waypoint_set:
            self.initial_waypoint(ang, car_pos_x, car_pos_y)
            self.initial_waypoint_set = True

        # check_next_waypoint returns the rotated coordinates of the chosen
        # waypoint, eliminating the redundant rotate_waypoint call that was
        # here in the original code.
        rotated_x, rotated_y = self.check_next_waypoint(ang, car_pos_x, car_pos_y)
        self.turn_angle(rotated_x, rotated_y)


def main(args=None):
    rclpy.init(args=args)
    print("PurePursuit Initialized")
    node = PurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
