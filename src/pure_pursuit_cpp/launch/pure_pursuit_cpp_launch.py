"""Start the C++ pure pursuit node.

Takes the same arguments as the original src/launch/pure_pursuit_launch.py:

    ros2 launch pure_pursuit_cpp pure_pursuit_cpp_launch.py \
        waypoints_path:=/abs/path/waypoints.csv min_speed:=2.0 max_speed:=3.0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = [
    # name, default, type, description
    ('DEBUG', '0', int, 'DEBUG print statements'),
    ('show_wp', '0', int, 'show current waypoint marker'),
    ('min_speed', '1.0', float, 'min vehicle speed (m/s)'),
    ('max_speed', '1.0', float, 'max vehicle speed (m/s)'),
    ('min_look_ahead', '1.0', float, 'min look-ahead distance (m)'),
    ('max_look_ahead', '1.0', float, 'max look-ahead distance (m)'),
    ('wp_per_meter', '10', int, 'interpolated waypoints per meter'),
    ('max_turn_deg', '20.0', float, 'maximum steering angle (degrees)'),
    ('waypoints_path', '', str, 'absolute path to waypoints.csv'),
    ('odom_topic', '/pf/pose/odom', str, 'odometry topic to subscribe to'),
]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, _, h in ARGS]
        + [Node(
            package='pure_pursuit_cpp',
            executable='pure_pursuit_cpp_exe',
            name='pure_pursuit_node',
            output='screen',
            parameters=[{
                n: ParameterValue(LaunchConfiguration(n), value_type=t)
                for n, _, t, _ in ARGS
            }],
        )])
