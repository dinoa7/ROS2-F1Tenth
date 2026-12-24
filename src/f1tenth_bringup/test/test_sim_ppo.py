"""Closed-loop test of both PPO drivers through ROS: the real node, fed by the
simulator bridge's lidar and odometry topics in real time, has to drive two
clean laps of Spielberg. `ppo` sees the lidar only, `ppo_map` is also told
where it is on the track.

The policy's own package tests it faster than real time in the bare simulator.
This test is about the ROS side: topics, timing, and the node itself.

Skipped without the simulator unless F1TENTH_REQUIRE_SIM=1 (see
test_sim_closed_loop.py).
"""
import os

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


@pytest.mark.parametrize('controller', ['ppo', 'ppo_map'])
def test_ppo_driver_laps_spielberg_through_ros(controller):
    with sim_harness.launch_race(
            log_path=os.path.join(LOG_DIR, f'{controller}.log'), controller=controller,
            map_path=sim_harness.SPIELBERG, **sim_harness.SPIELBERG_START):
        result = run(lambda r: r.laps >= 2, 180.0, map_yaml=sim_harness.SPIELBERG + '.yaml')
    print(f'\n{controller}: {result.to_json()}')
    assert result.odom_messages > 0, 'simulator never published odometry'
    assert not result.collided, f'car touched a wall: {result.to_json()}'
    assert result.reason == 'goal reached', f'no lap ({result.reason}): {result.to_json()}'
    # Follow the gap, the other lidar-only driver, takes about 75 s a lap.
    assert result.lap_times[1] < 60.0
