"""Start the follow-the-gap planner.

    ros2 launch f1tenth_gap_follow gap_follow_launch.py max_speed:=3.0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = [
    # name, default, type, description
    ('fov_deg', '180.0', float, 'forward field of view used (deg, total)'),
    ('max_range', '6.0', float, 'ranges are clipped to this (m)'),
    ('smoothing_window', '5', int, 'moving average width (beams)'),
    ('bubble_radius', '0.45', float, 'safety bubble around the closest point (m)'),
    ('car_half_width', '0.3', float, 'half the car width plus margin (m)'),
    ('disparity_threshold', '0.2', float, 'range jump treated as an obstacle edge (m)'),
    ('free_threshold', '1.2', float, 'beams reading further than this are free (m)'),
    ('plateau_ratio', '0.9', float, 'fraction of the gap max that counts as deep'),
    ('max_steering_deg', '24.0', float, 'steering limit (deg)'),
    ('steering_gain', '1.0', float, 'steering = gain * angle to the target'),
    ('side_clearance', '0.45', float, 'no turning toward a wall closer than this (m)'),
    ('max_speed', '5.0', float, 'speed on an open straight (m/s)'),
    ('min_speed', '1.5', float, 'speed when turning hard or close to a wall (m/s)'),
    ('slow_distance', '1.0', float, 'clearance ahead at which min_speed applies (m)'),
    ('fast_distance', '5.0', float, 'clearance ahead at which max_speed applies (m)'),
    ('scan_topic', '/scan', str, 'LaserScan topic'),
    ('drive_topic', '/drive', str, 'AckermannDriveStamped output topic'),
]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, _, h in ARGS]
        + [Node(
            package='f1tenth_gap_follow',
            executable='gap_follow_node',
            name='gap_follow_node',
            output='screen',
            parameters=[{
                n: ParameterValue(LaunchConfiguration(n), value_type=t)
                for n, _, t, _ in ARGS
            }],
        )])
