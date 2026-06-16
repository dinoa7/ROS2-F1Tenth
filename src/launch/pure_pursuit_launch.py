import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    print('\nPure Pursuit\nAdd "-s" to the end of the launch command to view arguments\n')

    # Set Defaults Here:
    DEBUG = '0'
    show_wp = '0'
    min_speed = '1.0'
    max_speed = '1.0'
    min_look_ahead = '1.0'
    max_look_ahead = '1.0'
    wp_per_meter = '10'
    max_turn_deg = '20.0'
    # Compute the waypoints path relative to this launch file's directory.
    # This is robust to any working directory at launch time, unlike the
    # original getcwd() approach in the node which broke if cwd was unexpected.
    waypoints_path = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'waypoints.csv')
    # Default to particle-filter odometry; override with odom_topic:=<topic>
    # to use the simulator topic (/ego_racecar/odom) without editing source code.
    odom_topic = '/pf/pose/odom'

    return LaunchDescription([
        DeclareLaunchArgument('DEBUG', default_value=DEBUG, description='DEBUG print statements'),
        DeclareLaunchArgument('show_wp', default_value=show_wp, description='show current waypoint marker'),
        DeclareLaunchArgument('min_speed', default_value=min_speed, description='min vehicle speed (m/s)'),
        DeclareLaunchArgument('max_speed', default_value=max_speed, description='max vehicle speed (m/s)'),
        DeclareLaunchArgument('min_look_ahead', default_value=min_look_ahead, description='min look-ahead distance (m)'),
        DeclareLaunchArgument('max_look_ahead', default_value=max_look_ahead, description='max look-ahead distance (m)'),
        DeclareLaunchArgument('wp_per_meter', default_value=wp_per_meter, description='interpolated waypoints per meter'),
        DeclareLaunchArgument('max_turn_deg', default_value=max_turn_deg, description='maximum steering angle (degrees)'),
        DeclareLaunchArgument('waypoints_path', default_value=waypoints_path, description='absolute path to waypoints.csv'),
        DeclareLaunchArgument('odom_topic', default_value=odom_topic, description='odometry topic to subscribe to'),
        Node(
            package='pure_pursuit',
            executable='pure_pursuit_exe',
            parameters=[
                {'DEBUG': LaunchConfiguration('DEBUG')},
                {'show_wp': LaunchConfiguration('show_wp')},
                {'min_speed': LaunchConfiguration('min_speed')},
                {'max_speed': LaunchConfiguration('max_speed')},
                {'min_look_ahead': LaunchConfiguration('min_look_ahead')},
                {'max_look_ahead': LaunchConfiguration('max_look_ahead')},
                {'wp_per_meter': LaunchConfiguration('wp_per_meter')},
                {'max_turn_deg': LaunchConfiguration('max_turn_deg')},
                {'waypoints_path': LaunchConfiguration('waypoints_path')},
                {'odom_topic': LaunchConfiguration('odom_topic')},
            ]
        )
    ])
