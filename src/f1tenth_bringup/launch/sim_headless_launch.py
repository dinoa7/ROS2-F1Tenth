"""Start only the f1tenth_gym_ros physics bridge, with no RViz or map server.

This is what the automated tests and the benchmark use. For the full
simulator with RViz use race_launch.py sim:=gui (needs the desktop image).

    ros2 launch f1tenth_bringup sim_headless_launch.py sx:=0.0 sy:=0.0 stheta:=0.0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEFAULT_MAP = '/sim_ws/src/f1tenth_gym_ros/maps/levine'


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('f1tenth_bringup'), 'config', 'sim.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'map_path', default_value=DEFAULT_MAP,
            description='map image path without the extension'),
        DeclareLaunchArgument('sx', default_value='0.0', description='start x (m)'),
        DeclareLaunchArgument('sy', default_value='0.0', description='start y (m)'),
        DeclareLaunchArgument('stheta', default_value='0.0', description='start yaw (rad)'),
        DeclareLaunchArgument(
            'num_agent', default_value='1', description='2 adds a second car (the opponent)'),
        DeclareLaunchArgument('sx1', default_value='2.0', description='opponent start x (m)'),
        DeclareLaunchArgument('sy1', default_value='0.5', description='opponent start y (m)'),
        DeclareLaunchArgument(
            'stheta1', default_value='0.0', description='opponent start yaw (rad)'),
        Node(
            package='f1tenth_gym_ros',
            executable='gym_bridge',
            name='bridge',
            output='screen',
            parameters=[config, {
                'map_path': LaunchConfiguration('map_path'),
                'sx': ParameterValue(LaunchConfiguration('sx'), value_type=float),
                'sy': ParameterValue(LaunchConfiguration('sy'), value_type=float),
                'stheta': ParameterValue(LaunchConfiguration('stheta'), value_type=float),
                'num_agent': ParameterValue(LaunchConfiguration('num_agent'), value_type=int),
                'sx1': ParameterValue(LaunchConfiguration('sx1'), value_type=float),
                'sy1': ParameterValue(LaunchConfiguration('sy1'), value_type=float),
                'stheta1': ParameterValue(LaunchConfiguration('stheta1'), value_type=float),
            }],
        ),
    ])
