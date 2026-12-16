"""Head-to-head tests: two cars on Spielberg, the ego starts 30 m behind a
slower car.

With the overtaking planner the ego has to get past without touching the other
car or a wall, against three different opponents. A control run with the plain
racing line follower, which does not know the other car exists, shows that the
scenario really ends in contact if nothing is done about it.

Skipped without the simulator unless F1TENTH_REQUIRE_SIM=1 (see
test_sim_closed_loop.py).
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import rclpy

from f1tenth_bringup import sim_harness
from f1tenth_bringup.duel_monitor import body_gap, run

REQUIRE_SIM = os.environ.get('F1TENTH_REQUIRE_SIM') == '1'
LOG_DIR = os.environ.get('F1TENTH_TEST_LOG_DIR', '/tmp/f1tenth_sim_logs')
HEAD_START = 100    # line points between the cars at the start, about 30 m


def test_body_gap_geometry():
    # Side by side, centres 0.55 m apart: 0.31 m wide bodies leave 0.24 m.
    assert body_gap((0.0, 0.0, 0.0), (0.0, 0.55, 0.0)) == pytest.approx(0.24, abs=1e-6)
    # Nose to tail, 1 m between the poses: 0.58 m long bodies leave 0.42 m.
    assert body_gap((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)) == pytest.approx(0.42, abs=1e-6)
    # Overlapping.
    assert body_gap((0.0, 0.0, 0.0), (0.3, 0.1, 0.4)) == 0.0
    # Crossed at right angles through each other's middle: no corner is inside
    # the other body, so this is the case a corner test alone would miss.
    assert body_gap((0.0, 0.0, 0.0), (0.275, -0.275, math.pi / 2.0)) < 0.2


@pytest.fixture(scope='module')
def ros():
    if not sim_harness.simulator_available():
        if REQUIRE_SIM:
            pytest.fail('F1TENTH_REQUIRE_SIM=1 but f1tenth_gym_ros is not installed')
        pytest.skip('f1tenth_gym_ros simulator not installed (run inside the Docker image)')
    os.makedirs(LOG_DIR, exist_ok=True)
    rclpy.init()
    yield
    rclpy.shutdown()


def duel(name, controller, goal, timeout, opponent='raceline', opponent_speed=0.5):
    line_path = os.path.join(
        get_package_share_directory('f1tenth_raceline'), 'config', 'spielberg_raceline.csv')
    line = np.loadtxt(line_path, delimiter=',', skiprows=1)

    def pose(index):
        (x0, y0), (x1, y1) = line[index, :2], line[index + 1, :2]
        return float(x0), float(y0), math.atan2(y1 - y0, x1 - x0)

    (sx, sy, stheta), (sx1, sy1, stheta1) = pose(0), pose(HEAD_START)
    with sim_harness.launch_race(
            log_path=os.path.join(LOG_DIR, f'duel_{name}.log'), controller=controller,
            opponent=opponent, opponent_speed_scale=opponent_speed,
            map_path=sim_harness.SPIELBERG,
            sx=sx, sy=sy, stheta=stheta, sx1=sx1, sy1=sy1, stheta1=stheta1):
        result = run(goal, timeout, sim_harness.SPIELBERG + '.yaml', line)
    print(f'\nduel_{name}: {result.to_json()}')
    return result


@pytest.mark.parametrize('opponent, opponent_speed', [
    ('raceline', 0.5),     # on our line at half speed: has to be driven around
    ('centerline', 0.5),   # in the middle of the road
    ('raceline', 0.7),     # quicker: only the longest straight is long enough to pass on
])
def test_overtakes_a_slower_car_without_contact(ros, opponent, opponent_speed):
    # Done when the ego is 10 m clear in front.
    result = duel(
        f'overtake_{opponent}_{opponent_speed}', 'overtake', lambda r: r.lead > 10.0,
        timeout=150.0, opponent=opponent, opponent_speed=opponent_speed)
    assert result.lead_start < -5.0, 'the ego did not start behind, the test proved nothing'
    assert not result.contact, f'the cars touched: {result.to_json()}'
    assert not result.wall_contact, f'a car touched a wall: {result.to_json()}'
    assert result.reason == 'goal reached', f'no overtake ({result.reason}): {result.to_json()}'
    assert result.min_body_gap > 0.08


def test_without_the_planner_the_same_run_ends_in_contact(ros):
    """Control experiment: the plain follower drives into the back of the slower car."""
    result = duel('control', 'raceline', lambda r: r.lead > 10.0, timeout=60.0)
    assert result.lead_start < -5.0
    assert result.contact, f'expected contact without the planner: {result.to_json()}'
