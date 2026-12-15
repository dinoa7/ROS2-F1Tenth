"""Start the wall follower.

    ros2 launch f1tenth_wall_follow wall_follow_launch.py side:=right straight_speed:=2.0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = [
    # name, default, type, description
    ('side', 'left', str, "wall to follow: 'left' or 'right'"),
    ('desired_distance', '0.9', float, 'distance to hold from the wall (m)'),
    ('lookahead', '0.6', float, 'how far ahead the distance is predicted (m)'),
    ('theta_deg', '50.0', float, 'angle between the two wall beams (deg)'),
    ('max_steering_deg', '24.0', float, 'steering limit (deg)'),
    ('kp', '1.0', float, 'proportional gain'),
    ('ki', '0.0', float, 'integral gain'),
    ('kd', '0.1', float, 'derivative gain'),
    ('derivative_time_constant', '0.1', float, 'low-pass on the derivative term (s)'),
    ('max_error', '0.3', float, 'distance error is clamped to +- this (m)'),
    ('front_clearance', '0.9', float, 'front guard distance, 0 disables (m)'),
    ('front_half_angle_deg', '20.0', float, 'half width of the front guard cone (deg)'),
    ('straight_speed', '1.5', float, 'speed when steering under 10 deg (m/s)'),
    ('gentle_speed', '1.0', float, 'speed when steering 10 to 20 deg (m/s)'),
    ('sharp_speed', '0.5', float, 'speed when steering over 20 deg (m/s)'),
    ('scan_topic', '/scan', str, 'LaserScan topic'),
    ('drive_topic', '/drive', str, 'AckermannDriveStamped output topic'),
]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, _, h in ARGS]
        + [Node(
            package='f1tenth_wall_follow',
            executable='wall_follow_node',
            name='wall_follow_node',
            output='screen',
            parameters=[{
                n: ParameterValue(LaunchConfiguration(n), value_type=t)
                for n, _, t, _ in ARGS
            }],
        )])
