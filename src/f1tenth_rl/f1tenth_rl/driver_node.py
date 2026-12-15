"""Drive the car with a trained policy.

Listens to the lidar and odometry, and 50 times a second (the rate the policy
was trained at) feeds the network and publishes its steering and speed.
"""
import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from f1tenth_rl.observation import build_observation, DriverConfig, to_command
from f1tenth_rl.policy import NumpyPolicy


class PpoDriver(Node):

    def __init__(self):
        super().__init__('ppo_driver_node')
        weights_path = self.declare_parameter('weights_path', '').value
        scan_topic = self.declare_parameter('scan_topic', '/scan').value
        odom_topic = self.declare_parameter('odom_topic', '/ego_racecar/odom').value
        drive_topic = self.declare_parameter('drive_topic', '/drive').value
        rate = self.declare_parameter('rate', 50.0).value
        # Scales the speed the policy asks for. Start well below 1.0 on a real car.
        self.speed_scale = self.declare_parameter('speed_scale', 1.0).value

        self.config = DriverConfig()
        self.policy = NumpyPolicy.load(weights_path)
        if self.policy.observation_size != self.config.observation_size:
            raise RuntimeError(
                f'{weights_path} expects {self.policy.observation_size} inputs, '
                f'this node builds {self.config.observation_size}')
        self.get_logger().info(f'loaded policy from {weights_path}')

        self.ranges = None
        self.speed = 0.0
        self.last_action = np.zeros(2)
        self.publisher = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.create_timer(1.0 / rate, self.on_timer)

    def on_scan(self, msg):
        self.ranges = msg.ranges

    def on_odom(self, msg):
        self.speed = msg.twist.twist.linear.x

    def on_timer(self):
        if self.ranges is None:
            return
        observation = build_observation(self.ranges, self.speed, self.last_action, self.config)
        self.last_action = self.policy.act(observation)
        steering, speed = to_command(self.last_action, self.config)
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.steering_angle = steering
        msg.drive.speed = speed * self.speed_scale
        self.publisher.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(PpoDriver())
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
