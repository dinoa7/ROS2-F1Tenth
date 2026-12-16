"""One entry point for the whole stack.

    ros2 launch f1tenth_bringup race_launch.py controller:=gap_follow sim:=headless
    ros2 launch f1tenth_bringup race_launch.py controller:=pure_pursuit_cpp sim:=gui aeb:=true
    ros2 launch f1tenth_bringup race_launch.py controller:=wall_follow \
        odom_topic:=/odom                                   # on the car, no simulator

    ros2 launch f1tenth_bringup race_launch.py controller:=raceline sim:=headless \
        map_path:=/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map stheta:=0.276

    ros2 launch f1tenth_bringup race_launch.py controller:=overtake opponent:=centerline \
        sim:=headless map_path:=/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map \
        sx:=0.1674 sy:=-0.6413 stheta:=0.2607 sx1:=11.6 sy1:=3.2 stheta1:=0.27

controller: gap_follow | wall_follow | pure_pursuit | pure_pursuit_cpp | raceline | ppo |
            ppo_map | overtake | none
opponent:   none | centerline | raceline   (sim:=headless only: a second, slower car
            driving that line)
sim:        none | headless | gui

With aeb:=true the controller publishes to /drive_raw and the AEB node sits
between it and /drive.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONTROLLERS = (
    'gap_follow', 'wall_follow', 'pure_pursuit', 'pure_pursuit_cpp', 'raceline', 'ppo',
    'ppo_map', 'overtake', 'none')
OPPONENTS = ('none', 'centerline', 'raceline')
SIMS = ('none', 'headless', 'gui')


def _as_bool(text):
    return text.strip().lower() in ('1', 'true', 'yes', 'on')


def _setup(context):
    share = get_package_share_directory('f1tenth_bringup')
    controller = LaunchConfiguration('controller').perform(context)
    sim = LaunchConfiguration('sim').perform(context)
    aeb = _as_bool(LaunchConfiguration('aeb').perform(context))
    params_file = LaunchConfiguration('params_file').perform(context)
    odom_topic = LaunchConfiguration('odom_topic').perform(context)
    scan_topic = LaunchConfiguration('scan_topic').perform(context)
    waypoints_path = LaunchConfiguration('waypoints_path').perform(context)

    opponent = LaunchConfiguration('opponent').perform(context)
    if opponent not in OPPONENTS:
        raise RuntimeError(f"opponent must be one of {OPPONENTS}, got '{opponent}'")
    if opponent != 'none' and sim != 'headless':
        raise RuntimeError('an opponent needs sim:=headless')
    if controller not in CONTROLLERS:
        raise RuntimeError(f"controller must be one of {CONTROLLERS}, got '{controller}'")
    if sim not in SIMS:
        raise RuntimeError(f"sim must be one of {SIMS}, got '{sim}'")

    # With AEB in the loop the controller talks to the gate, not to the car.
    drive_out = '/drive_raw' if aeb else '/drive'
    actions = []

    if sim == 'headless':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'sim_headless_launch.py')),
            launch_arguments={
                'map_path': LaunchConfiguration('map_path'),
                'sx': LaunchConfiguration('sx'),
                'sy': LaunchConfiguration('sy'),
                'stheta': LaunchConfiguration('stheta'),
                'num_agent': '2' if opponent != 'none' else '1',
                'sx1': LaunchConfiguration('sx1'),
                'sy1': LaunchConfiguration('sy1'),
                'stheta1': LaunchConfiguration('stheta1'),
            }.items()))
    elif sim == 'gui':
        # Upstream launch: bridge + RViz + map server, configured by its own sim.yaml.
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('f1tenth_gym_ros'),
                'launch', 'gym_bridge_launch.py'))))

    if controller == 'gap_follow':
        actions.append(Node(
            package='f1tenth_gap_follow', executable='gap_follow_node',
            name='gap_follow_node', output='screen',
            parameters=[params_file, {'scan_topic': scan_topic, 'drive_topic': drive_out}]))
    elif controller == 'wall_follow':
        actions.append(Node(
            package='f1tenth_wall_follow', executable='wall_follow_node',
            name='wall_follow_node', output='screen',
            parameters=[params_file, {'scan_topic': scan_topic, 'drive_topic': drive_out}]))
    elif controller in ('pure_pursuit', 'pure_pursuit_cpp'):
        package, executable = {
            'pure_pursuit': ('pure_pursuit', 'pure_pursuit_exe'),
            'pure_pursuit_cpp': ('pure_pursuit_cpp', 'pure_pursuit_cpp_exe'),
        }[controller]
        actions.append(Node(
            package=package, executable=executable,
            name='pure_pursuit_node', output='screen',
            parameters=[params_file, {
                'waypoints_path': waypoints_path,
                'odom_topic': odom_topic,
                'show_wp': 1 if sim == 'gui' else 0,
            }],
            # Both nodes publish on the relative topic "drive".
            remappings=[('drive', drive_out)]))

    elif controller == 'raceline':
        raceline_path = LaunchConfiguration('raceline_path').perform(context)
        if not raceline_path:
            raceline_path = os.path.join(
                get_package_share_directory('f1tenth_raceline'),
                'config', 'spielberg_raceline.csv')
        actions.append(Node(
            package='f1tenth_raceline', executable='raceline_follower_node',
            name='raceline_follower_node', output='screen',
            parameters=[params_file, {
                'raceline_path': raceline_path,
                'odom_topic': odom_topic,
                'drive_topic': drive_out,
            }]))

    elif controller == 'overtake':
        raceline_path = LaunchConfiguration('raceline_path').perform(context)
        if not raceline_path:
            raceline_path = os.path.join(
                get_package_share_directory('f1tenth_raceline'),
                'config', 'spielberg_raceline.csv')
        actions.append(Node(
            package='f1tenth_overtake', executable='overtake_node',
            name='overtake_node', output='screen',
            parameters=[params_file, {
                'raceline_path': raceline_path,
                'odom_topic': odom_topic,
                'opponent_odom_topic': '/opp_racecar/odom',
                'drive_topic': drive_out,
            }]))
    elif controller in ('ppo', 'ppo_map'):
        # ppo drives from lidar alone. ppo_map is also told where it is on the track.
        weights_path = LaunchConfiguration('weights_path').perform(context)
        if not weights_path:
            name = 'ppo_spielberg_map.npz' if controller == 'ppo_map' else 'ppo_spielberg.npz'
            weights_path = os.path.join(
                get_package_share_directory('f1tenth_rl'), 'config', name)
        centerline_path = LaunchConfiguration('centerline_path').perform(context)
        if not centerline_path:
            centerline_path = os.path.join(
                get_package_share_directory('f1tenth_raceline'), 'config',
                'spielberg_centerline.csv')
        actions.append(Node(
            package='f1tenth_rl', executable='ppo_driver_node',
            name='ppo_driver_node', output='screen',
            parameters=[params_file, {
                'weights_path': weights_path,
                'centerline_path': centerline_path,
                'scan_topic': scan_topic,
                'odom_topic': odom_topic,
                'drive_topic': drive_out,
            }]))

    if opponent != 'none':
        # The other car: the same line follower, slowed down.
        # The simulator only starts stepping once both cars have a driver.
        actions.append(Node(
            package='f1tenth_raceline', executable='raceline_follower_node',
            name='opponent_driver', output='screen',
            parameters=[{
                'raceline_path': os.path.join(
                    get_package_share_directory('f1tenth_raceline'),
                    'config', f'spielberg_{opponent}.csv'),
                'odom_topic': '/opp_racecar/odom',
                'drive_topic': '/opp_drive',
                'speed_scale': float(
                    LaunchConfiguration('opponent_speed_scale').perform(context)),
            }]))

    if aeb:
        actions.append(Node(
            package='f1tenth_aeb', executable='aeb_node',
            name='aeb_node', output='screen',
            parameters=[params_file, {
                'scan_topic': scan_topic,
                'odom_topic': odom_topic,
                'drive_in_topic': '/drive_raw',
                'drive_topic': '/drive',
                'latch': _as_bool(LaunchConfiguration('aeb_latch').perform(context)),
            }]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('f1tenth_bringup')
    return LaunchDescription([
        DeclareLaunchArgument(
            'controller', default_value='gap_follow',
            description=' | '.join(CONTROLLERS)),
        DeclareLaunchArgument('sim', default_value='none', description=' | '.join(SIMS)),
        DeclareLaunchArgument(
            'aeb', default_value='false',
            description='put automatic emergency braking between the controller and /drive'),
        DeclareLaunchArgument(
            'aeb_latch', default_value='true',
            description='hold the brake until /aeb_node/reset is called'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(share, 'config', 'controllers.yaml'),
            description='controller parameters'),
        DeclareLaunchArgument(
            'waypoints_path',
            default_value=os.path.join(share, 'config', 'levine_waypoints.csv'),
            description='waypoints for pure pursuit, rows of (map y, map x)'),
        DeclareLaunchArgument(
            'raceline_path', default_value='',
            description='controller:=raceline only: CSV of x, y, speed '
                        '(default: the Spielberg racing line in f1tenth_raceline)'),
        DeclareLaunchArgument(
            'weights_path', default_value='',
            description='controller:=ppo or ppo_map: trained policy (.npz) '
                        '(default: the Spielberg policy in f1tenth_rl)'),
        DeclareLaunchArgument(
            'centerline_path', default_value='',
            description='controller:=ppo_map only: centerline CSV the policy was '
                        'trained on (default: Spielberg)'),
        DeclareLaunchArgument(
            'odom_topic', default_value='/ego_racecar/odom',
            description='odometry topic (simulator default; /pf/pose/odom on the car)'),
        DeclareLaunchArgument('scan_topic', default_value='/scan', description='LaserScan topic'),
        DeclareLaunchArgument(
            'map_path', default_value='/sim_ws/src/f1tenth_gym_ros/maps/levine',
            description='sim:=headless only: map image path without extension'),
        DeclareLaunchArgument('sx', default_value='0.0', description='sim start x (m)'),
        DeclareLaunchArgument('sy', default_value='0.0', description='sim start y (m)'),
        DeclareLaunchArgument('stheta', default_value='0.0', description='sim start yaw (rad)'),
        DeclareLaunchArgument(
            'opponent', default_value='none', description=' | '.join(OPPONENTS)),
        DeclareLaunchArgument(
            'opponent_speed_scale', default_value='0.5',
            description="opponent speed as a fraction of its line's speed profile"),
        DeclareLaunchArgument('sx1', default_value='2.0', description='opponent start x (m)'),
        DeclareLaunchArgument('sy1', default_value='0.5', description='opponent start y (m)'),
        DeclareLaunchArgument(
            'stheta1', default_value='0.0', description='opponent start yaw (rad)'),
        OpaqueFunction(function=_setup),
    ])
