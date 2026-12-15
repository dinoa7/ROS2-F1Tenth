"""Start the automatic emergency braking node on its own.

    ros2 launch f1tenth_aeb aeb_launch.py ttc_threshold:=0.5 latch:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = [
    # name, default, type, description
    ('ttc_threshold', '0.4', float, 'brake when time to collision drops below this (s)'),
    ('release_threshold', '1.0', float, 'release above this TTC when latch is false (s)'),
    ('trigger_count', '2', int, 'consecutive scans under the threshold before braking'),
    ('latch', 'true', bool, 'hold the brake until ~/reset is called'),
    ('range_offset', '0.1', float, 'lidar to front bumper distance (m)'),
    ('scan_topic', '/scan', str, 'LaserScan topic'),
    ('odom_topic', '/ego_racecar/odom', str, 'Odometry topic used for the car speed'),
    ('drive_in_topic', '/drive_raw', str, 'controller commands to gate'),
    ('drive_topic', '/drive', str, 'commands sent to the car'),
]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, _, h in ARGS]
        + [Node(
            package='f1tenth_aeb',
            executable='aeb_node',
            name='aeb_node',
            output='screen',
            parameters=[{
                n: ParameterValue(LaunchConfiguration(n), value_type=t)
                for n, _, t, _ in ARGS
            }],
        )])
