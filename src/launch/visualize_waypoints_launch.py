import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    print('\nVisualize Waypoints\nAdd "-s" to the end of the launch command to view arguments\n')

    # Set Defaults Here:
    wp_per_meter = '10'
    # Compute the waypoints path relative to this launch file's directory.
    # This is robust to any working directory at launch time, unlike the
    # original getcwd() approach in the node which broke if cwd was unexpected.
    waypoints_path = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'waypoints.csv')

    return LaunchDescription([
        DeclareLaunchArgument('wp_per_meter', default_value=wp_per_meter, description='interpolated waypoints per meter'),
        DeclareLaunchArgument('waypoints_path', default_value=waypoints_path, description='absolute path to waypoints.csv'),
        Node(
            package='visualize_waypoints',
            executable='visualize_waypoints_exe',
            parameters=[
                {'wp_per_meter': LaunchConfiguration('wp_per_meter')},
                {'waypoints_path': LaunchConfiguration('waypoints_path')},
            ]
        )
    ])
