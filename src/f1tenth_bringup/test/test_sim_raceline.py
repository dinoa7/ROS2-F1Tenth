"""Closed-loop comparison: the same follower drives the Spielberg centerline
and the minimum-curvature racing line, each with a speed profile built from
the same vehicle limits. The racing line has to be clean and faster.

Each run starts with the car sitting on the line it is about to drive. Lap 1
starts from standstill, so the comparison uses lap 2, a flying lap.

Skipped without the simulator unless F1TENTH_REQUIRE_SIM=1 (see
test_sim_closed_loop.py).
"""
import json
import math
import os

from ament_index_python.packages import get_package_share_directory
import pytest
import rclpy

from f1tenth_bringup import sim_harness
from f1tenth_bringup.sim_monitor import run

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


def two_laps(name):
    line = os.path.join(
        get_package_share_directory('f1tenth_raceline'), 'config', f'spielberg_{name}.csv')
    with open(line) as f:
        f.readline()  # header
        (x0, y0, _), (x1, y1, _) = (map(float, f.readline().split(',')) for _ in range(2))
    with sim_harness.launch_race(
            log_path=os.path.join(LOG_DIR, f'raceline_{name}.log'),
            controller='raceline', raceline_path=line, map_path=sim_harness.SPIELBERG,
            sx=x0, sy=y0, stheta=math.atan2(y1 - y0, x1 - x0)):
        result = run(
            lambda r: r.laps >= 2, 180.0, map_yaml=sim_harness.SPIELBERG + '.yaml')
    print(f'\nraceline_{name}: {result.to_json()}')
    return result


@pytest.fixture(scope='module')
def laps():
    return {name: two_laps(name) for name in ('centerline', 'raceline')}


@pytest.mark.parametrize('name', ['centerline', 'raceline'])
def test_follower_drives_two_clean_laps(laps, name):
    result = laps[name]
    assert result.odom_messages > 0, 'simulator never published odometry'
    assert not result.collided, f'car touched a wall: {result.to_json()}'
    assert result.reason == 'goal reached', f'no lap ({result.reason}): {result.to_json()}'
    assert result.max_speed > 7.0   # the profile tops out at 8 m/s on the straights


def test_racing_line_laps_faster_than_the_centerline(laps):
    centre, line = laps['centerline'], laps['raceline']
    assert centre.laps >= 2 and line.laps >= 2
    flying = {'centerline': centre.lap_times[1], 'raceline': line.lap_times[1]}
    print(f'\nraceline_comparison: {json.dumps(flying)}')
    assert flying['raceline'] < flying['centerline'] - 0.5, flying
