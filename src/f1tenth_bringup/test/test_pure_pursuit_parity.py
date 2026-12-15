"""The C++ pure pursuit port must make the same decisions as the Python node.

Both implementations are fed the same 2000 noisy poses around a track and
every output is compared: the waypoint each one locked on to, the steering
angle and the speed. This needs no simulator, so it runs anywhere the
workspace builds.
"""
import os

import pytest

from f1tenth_bringup.pure_pursuit_compare import (
    make_poses, Params, PythonReplay, run_cpp)

HERE = os.path.dirname(os.path.abspath(__file__))
TRACKS = {
    # The waypoint file from the original coursework repository.
    'original_class_track': os.path.join(HERE, '..', '..', 'waypoints.csv'),
    # Recorded in the simulator, see f1tenth_bringup/record_waypoints.py.
    'levine': os.path.join(HERE, '..', 'config', 'levine_waypoints.csv'),
}
PARAM_SETS = {
    'sim_tuning': Params(),
    # The values from src/launch/launch_commands.txt in the original repo.
    'original_race_tuning': Params(
        min_speed=2.0, max_speed=3.0, min_look_ahead=1.5, max_look_ahead=2.0,
        max_turn_deg=20.0),
    'node_defaults': Params(
        min_speed=1.0, max_speed=1.0, min_look_ahead=1.0, max_look_ahead=1.0,
        max_turn_deg=20.0),
}

CASES = [(track, tuning) for track in TRACKS for tuning in PARAM_SETS]


@pytest.fixture(scope='module')
def results():
    """Run every case once. rclpy can only be initialised once per parameter set."""
    out = {}
    for track, tuning in CASES:
        path = os.path.abspath(TRACKS[track])
        params = PARAM_SETS[tuning]
        poses = make_poses(path, count=2000)
        python = PythonReplay(path, params)
        try:
            python_out = python.run(poses)
        finally:
            python.close()
        out[(track, tuning)] = (python_out, run_cpp(path, poses, params))
    return out


@pytest.mark.parametrize('track,tuning', CASES)
def test_cpp_matches_python(results, track, tuning):
    python_out, cpp_out = results[(track, tuning)]
    assert len(python_out) == len(cpp_out) == 2000

    index_mismatches = [i for i, (p, c) in enumerate(zip(python_out, cpp_out)) if p[2] != c[2]]
    assert not index_mismatches, (
        f'different target waypoint at {len(index_mismatches)} poses, '
        f'first at pose {index_mismatches[0]}')

    worst_steering = max(abs(p[0] - c[0]) for p, c in zip(python_out, cpp_out))
    worst_speed = max(abs(p[1] - c[1]) for p, c in zip(python_out, cpp_out))
    print(f'\n{track}/{tuning}: max steering diff {worst_steering:.3e} rad, '
          f'max speed diff {worst_speed:.3e} m/s')
    assert worst_steering < 1e-9
    assert worst_speed < 1e-12


@pytest.mark.parametrize('track,tuning', CASES)
def test_replay_actually_exercises_the_controller(results, track, tuning):
    """Guard against a vacuous pass, e.g. every output being zero."""
    python_out, _ = results[(track, tuning)]
    steering = [p[0] for p in python_out]
    assert max(steering) > 0.05 and min(steering) < -0.05, 'never steered both ways'
    assert len({p[2] for p in python_out}) > 100, 'target waypoint barely moved'
    if PARAM_SETS[tuning].min_speed != PARAM_SETS[tuning].max_speed:
        assert len({p[1] for p in python_out}) == 3, 'did not hit all three speed tiers'
