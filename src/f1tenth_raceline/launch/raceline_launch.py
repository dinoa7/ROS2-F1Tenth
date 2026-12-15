"""Drive a racing line.

    ros2 launch f1tenth_raceline raceline_launch.py \\
        raceline_path:=/path/to/raceline.csv odom_topic:=/ego_racecar/odom

Defaults to the Spielberg racing line that ships with the package.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('f1tenth_raceline')
    return LaunchDescription([
        DeclareLaunchArgument(
            'raceline_path',
            default_value=os.path.join(share, 'config', 'spielberg_raceline.csv'),
            description='CSV with columns x, y, speed'),
        DeclareLaunchArgument('odom_topic', default_value='/ego_racecar/odom'),
        DeclareLaunchArgument('drive_topic', default_value='/drive'),
        DeclareLaunchArgument(
            'speed_scale', default_value='1.0',
            description='multiplies the speed profile; start well below 1.0 on a real car'),
        Node(
            package='f1tenth_raceline', executable='raceline_follower_node',
            name='raceline_follower_node', output='screen',
            parameters=[{
                'raceline_path': LaunchConfiguration('raceline_path'),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'drive_topic': LaunchConfiguration('drive_topic'),
                'speed_scale': ParameterValue(
                    LaunchConfiguration('speed_scale'), value_type=float),
            }]),
    ])
