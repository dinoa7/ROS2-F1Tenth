"""Drive with the trained PPO policy.

    ros2 launch f1tenth_rl ppo_launch.py speed_scale:=0.5
    ros2 launch f1tenth_rl ppo_launch.py \
        weights_path:=$(ros2 pkg prefix f1tenth_rl)/share/f1tenth_rl/config/ppo_spielberg_map.npz
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('f1tenth_rl')
    return LaunchDescription([
        DeclareLaunchArgument(
            'weights_path', default_value=os.path.join(share, 'config', 'ppo_spielberg.npz')),
        # Only read by a map-position policy (ppo_spielberg_map.npz).
        DeclareLaunchArgument(
            'centerline_path', default_value=os.path.join(
                get_package_share_directory('f1tenth_raceline'), 'config',
                'spielberg_centerline.csv')),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('odom_topic', default_value='/ego_racecar/odom'),
        DeclareLaunchArgument('drive_topic', default_value='/drive'),
        DeclareLaunchArgument('speed_scale', default_value='1.0'),
        Node(
            package='f1tenth_rl', executable='ppo_driver_node',
            name='ppo_driver_node', output='screen',
            parameters=[{
                'weights_path': LaunchConfiguration('weights_path'),
                'centerline_path': LaunchConfiguration('centerline_path'),
                'scan_topic': LaunchConfiguration('scan_topic'),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'drive_topic': LaunchConfiguration('drive_topic'),
                'speed_scale': ParameterValue(
                    LaunchConfiguration('speed_scale'), value_type=float),
            }]),
    ])
