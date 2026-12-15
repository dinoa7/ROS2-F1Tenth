"""Closed-loop tests: every controller drives the simulated car for real.

Each test starts the f1tenth_gym_ros physics bridge and the actual node
through race_launch.py, exactly as a person would, then watches odometry.
A lap only counts if the car never touches a wall, judged from the map and
not from the controller's own opinion.

The simulator is only present in the Docker image. Elsewhere these tests are
skipped, unless F1TENTH_REQUIRE_SIM=1 is set (as it is in the image and in
CI), in which case a missing simulator is a failure, not a skip.
"""
import os
import time

import pytest
import rclpy

from f1tenth_bringup import sim_harness
from f1tenth_bringup.sim_monitor import SimMonitor, run

REQUIRE_SIM = os.environ.get('F1TENTH_REQUIRE_SIM') == '1'
LOG_DIR = os.environ.get('F1TENTH_TEST_LOG_DIR', '/tmp/f1tenth_sim_logs')


@pytest.fixture(scope='module', autouse=True)
def ros():
    if not sim_harness.simulator_available():
        if REQUIRE_SIM:
            pytest.fail('F1TENTH_REQUIRE_SIM=1 but f1tenth_gym_ros is not installed')
        pytest.skip('f1tenth_gym_ros simulator not installed (run inside the Docker image)')
    os.makedirs(LOG_DIR, exist_ok=True)
    rclpy.init()
    yield
    rclpy.shutdown()


def drive(name, goal, timeout, map_path=sim_harness.LEVINE, **launch_args):
    """Launch the stack, wait for `goal`, return the RunResult."""
    log_path = os.path.join(LOG_DIR, f'{name}.log')
    if map_path != sim_harness.LEVINE:
        launch_args['map_path'] = map_path
    with sim_harness.launch_race(log_path=log_path, **launch_args):
        result = run(goal, timeout, map_yaml=map_path + '.yaml')
    print(f'\n{name}: {result.to_json()}')
    return result


def assert_clean_lap(result):
    assert result.odom_messages > 0, 'simulator never published odometry'
    assert not result.collided, f'car touched a wall: {result.to_json()}'
    assert result.reason == 'goal reached', f'no lap ({result.reason}): {result.to_json()}'
    assert result.laps >= 1


def one_lap(result):
    return result.laps >= 1


def test_wall_follow_laps_the_levine_hallway():
    result = drive('wall_follow', one_lap, timeout=120.0, controller='wall_follow')
    assert_clean_lap(result)
    assert result.distance > 50.0  # the loop is about 60 m


def test_gap_follow_laps_the_spielberg_circuit():
    result = drive(
        'gap_follow', one_lap, timeout=180.0, map_path=sim_harness.SPIELBERG,
        controller='gap_follow', **sim_harness.SPIELBERG_START)
    assert_clean_lap(result)
    assert result.distance > 300.0  # the circuit is about 333 m
    assert result.max_speed > 4.0   # and it should be using the straights


def test_pure_pursuit_python_laps_levine():
    result = drive('pure_pursuit_python', one_lap, timeout=90.0, controller='pure_pursuit')
    assert_clean_lap(result)


def test_pure_pursuit_cpp_laps_levine():
    result = drive('pure_pursuit_cpp', one_lap, timeout=90.0, controller='pure_pursuit_cpp')
    assert_clean_lap(result)


# The braking scenario: the car sits in the right-hand corridor of Levine
# pointing at the end wall 8.5 m away with the throttle held at 3 m/s.
WALL_RUN = {'controller': 'none', 'sx': 9.75, 'sy': 1.0, 'stheta': 1.5708}


def test_without_aeb_the_stuck_throttle_run_hits_the_wall():
    """Control experiment: proves the scenario really does end in a crash."""
    with sim_harness.launch_race(
            log_path=os.path.join(LOG_DIR, 'no_aeb.log'), aeb='false', **WALL_RUN):
        with sim_harness.publish_constant_drive(3.0, topic='/drive'):
            result = run(lambda r: False, 12.0, stop_on_stall=False)
    print(f'\nno_aeb: {result.to_json()}')
    assert result.max_speed > 2.5
    assert result.collided, f'expected a crash without AEB: {result.to_json()}'


def test_aeb_stops_the_car_before_the_wall():
    with sim_harness.launch_race(
            log_path=os.path.join(LOG_DIR, 'aeb.log'), aeb='true', **WALL_RUN):
        with sim_harness.publish_constant_drive(3.0, topic='/drive_raw'):
            monitor = SimMonitor()
            # Throttle stays held the whole time. Done = got up to speed, then stood still.
            result = run(
                lambda r: r.max_speed > 2.5 and r.stalled, 20.0,
                stop_on_stall=False, node=monitor)
            stopped_at = result.final_pose
            # Keep watching: a latched brake must hold against the throttle.
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                rclpy.spin_once(monitor, timeout_sec=0.1)
            monitor.destroy_node()
    print(f'\naeb: {result.to_json()}')
    assert result.max_speed > 2.5, 'car never got up to speed, the test proved nothing'
    assert result.reason == 'goal reached', f'car did not stop: {result.to_json()}'
    assert not result.collided, f'AEB braked too late: {result.to_json()}'
    assert result.min_clearance > 0.1, 'stopped, but with no margin'
    assert abs(result.final_speed) < 0.05
    moved = abs(result.final_pose[1] - stopped_at[1])
    assert moved < 0.05, f'latched brake let the car creep {moved:.2f} m'


def test_aeb_does_not_trigger_on_a_clean_lap():
    """A false positive would latch the brake and the lap would never finish."""
    result = drive(
        'pure_pursuit_cpp_with_aeb', one_lap, timeout=90.0,
        controller='pure_pursuit_cpp', aeb='true')
    assert_clean_lap(result)
