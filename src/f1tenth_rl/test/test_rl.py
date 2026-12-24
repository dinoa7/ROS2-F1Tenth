"""Tests for the PPO driver's plumbing and for the shipped policy.

The first group needs nothing but NumPy. The last group drives the shipped
policy in f1tenth_gym and is skipped where the simulator is not installed,
unless F1TENTH_REQUIRE_SIM=1.
"""
import math
import os

import numpy as np
import pytest

from f1tenth_rl.observation import (
    build_observation, config_for, downsample_scan, DriverConfig, MAP_CONFIG, to_command,
    TrackView)
from f1tenth_rl.policy import NumpyPolicy, reference_cases
from f1tenth_rl.progress import Progress

HERE = os.path.dirname(os.path.abspath(__file__))
WEIGHTS = os.path.join(os.path.dirname(HERE), 'config', 'ppo_spielberg.npz')
MAP_WEIGHTS = os.path.join(os.path.dirname(HERE), 'config', 'ppo_spielberg_map.npz')
RACELINE_CONFIG = os.path.join(
    os.path.dirname(os.path.dirname(HERE)), 'f1tenth_raceline', 'config')
SPIELBERG = '/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map'
REQUIRE_SIM = os.environ.get('F1TENTH_REQUIRE_SIM') == '1'


# --- observation -----------------------------------------------------------

def test_downsample_keeps_the_closest_reading_in_each_slice():
    ranges = np.full(1080, 5.0)
    ranges[503] = 0.7                      # one thin obstacle
    reduced = downsample_scan(ranges)
    assert reduced.shape == (108,)
    assert reduced[50] == pytest.approx(0.07)
    assert np.delete(reduced, 50) == pytest.approx(np.full(107, 0.5))


def test_downsample_clips_and_handles_missing_returns():
    ranges = np.full(1080, 30.0)
    ranges[0] = np.inf
    ranges[1] = np.nan
    ranges[500] = -1.0
    reduced = downsample_scan(ranges)
    assert reduced.max() == 1.0
    assert reduced.min() == 0.0
    assert np.all(np.isfinite(reduced))


def test_downsample_works_for_other_scan_sizes_and_rejects_tiny_ones():
    assert downsample_scan(np.ones(721)).shape == (108,)
    with pytest.raises(ValueError):
        downsample_scan(np.ones(50))


def test_observation_layout():
    config = DriverConfig()
    observation = build_observation(np.full(1080, 2.0), 4.0, [0.5, -0.25], config)
    assert observation.shape == (config.observation_size,) == (111,)
    assert observation.dtype == np.float32
    assert observation[:108] == pytest.approx(np.full(108, 0.2))
    assert observation[108] == pytest.approx(0.5)          # 4 of 8 m/s
    assert observation[109:] == pytest.approx([0.5, -0.25])


def test_command_scaling_and_clipping():
    config = DriverConfig()
    assert to_command([0.0, -1.0]) == pytest.approx((0.0, config.min_speed))
    assert to_command([1.0, 1.0]) == pytest.approx((config.max_steering, config.max_speed))
    assert to_command([-1.0, 0.0]) == pytest.approx((-config.max_steering, 4.5))
    assert to_command([5.0, 9.0]) == pytest.approx((config.max_steering, config.max_speed))


# --- map position ----------------------------------------------------------

def test_track_features_on_a_circle():
    # Counter-clockwise circle of radius 10: the track always bends left.
    view = TrackView(circle())
    on_line = view.features(10.0, 0.0, math.pi / 2.0)
    assert on_line[0] == pytest.approx(0.0, abs=0.02)
    assert on_line[1] == pytest.approx(0.0, abs=0.02)
    # d metres ahead the track has turned d / radius radians to the left.
    expected = np.array(MAP_CONFIG.lookahead) / 10.0 / math.pi
    assert on_line[2:] == pytest.approx(expected, abs=0.02)


def test_track_features_offset_and_heading_signs():
    view = TrackView(circle())
    inside = view.features(9.4, 0.0, math.pi / 2.0)      # left of a left-hand bend
    outside = view.features(10.6, 0.0, math.pi / 2.0)
    assert inside[0] == pytest.approx(0.6 / MAP_CONFIG.max_offset, abs=0.02)
    assert outside[0] == pytest.approx(-0.6 / MAP_CONFIG.max_offset, abs=0.02)
    turned_left = view.features(10.0, 0.0, math.pi / 2.0 + 0.3)
    assert turned_left[1] == pytest.approx(0.3 / (math.pi / 2.0), abs=0.02)
    far_off = view.features(30.0, 0.0, -math.pi / 2.0)
    assert np.all(np.abs(far_off) <= 1.0)                # clipped


def test_track_features_wrap_across_the_start_line():
    view = TrackView(circle())
    angle = -0.05                                         # just before the start line
    features = view.features(10.0 * math.cos(angle), 10.0 * math.sin(angle),
                             angle + math.pi / 2.0)
    expected = np.array(MAP_CONFIG.lookahead) / 10.0 / math.pi
    assert features[2:] == pytest.approx(expected, abs=0.02)


def test_map_observation_layout_and_config_lookup():
    features = np.linspace(-1.0, 1.0, MAP_CONFIG.track_size)
    observation = build_observation(np.full(1080, 2.0), 4.0, [0.5, -0.25], MAP_CONFIG, features)
    assert observation.shape == (MAP_CONFIG.observation_size,) == (123,)
    assert observation[109:111] == pytest.approx([0.5, -0.25])
    assert observation[111:] == pytest.approx(features)
    assert config_for(111) == DriverConfig()
    assert config_for(123) == MAP_CONFIG
    with pytest.raises(ValueError):
        config_for(7)
    with pytest.raises(ValueError):      # the map driver cannot run without its position
        build_observation(np.full(1080, 2.0), 4.0, [0.0, 0.0], MAP_CONFIG)
    with pytest.raises(ValueError):
        build_observation(np.full(1080, 2.0), 4.0, [0.0, 0.0], DriverConfig(), features)


# --- progress --------------------------------------------------------------

def circle(radius=10.0, count=200):
    angle = np.arange(count) * 2.0 * math.pi / count
    return np.column_stack([radius * np.cos(angle), radius * np.sin(angle)])


def test_progress_counts_distance_and_laps_across_the_start_line():
    progress = Progress(circle())
    assert progress.length == pytest.approx(2.0 * math.pi * 10.0, rel=1e-3)
    progress.reset(10.0, 0.0)
    total = 0.0
    for step in range(1, 501):             # two and a half times round
        angle = step * 2.0 * math.pi / 200
        total += progress.update(10.3 * math.cos(angle), 10.3 * math.sin(angle))
    assert total == pytest.approx(2.5 * progress.length, rel=1e-3)
    assert progress.laps == pytest.approx(2.5, abs=0.01)
    assert progress.offset(10.3 * math.cos(angle), 10.3 * math.sin(angle)) == pytest.approx(0.3)


def test_progress_is_negative_when_driving_backwards():
    progress = Progress(circle())
    progress.reset(10.0, 0.0)
    assert progress.update(10.0 * math.cos(-0.1), 10.0 * math.sin(-0.1)) < 0.0


def test_progress_start_pose_points_along_the_track():
    x, y, heading = Progress(circle()).pose(0)
    assert (x, y) == pytest.approx((10.0, 0.0))
    assert heading == pytest.approx(math.pi / 2.0, abs=0.05)


# --- policy ----------------------------------------------------------------

def test_policy_forward_pass_by_hand():
    policy = NumpyPolicy(
        [np.array([[1.0, -1.0], [0.5, 0.5]]), np.array([[2.0, 0.0], [0.0, 10.0]])],
        [np.array([0.0, 0.1]), np.array([-0.5, 0.0])])
    hidden = np.tanh([1.0 * 0.3 - 0.2, 0.5 * 0.3 + 0.5 * 0.2 + 0.1])
    expected = np.clip([2.0 * hidden[0] - 0.5, 10.0 * hidden[1]], -1.0, 1.0)
    assert policy.act([0.3, 0.2]) == pytest.approx(expected)
    assert policy.act([0.3, 0.2])[1] == 1.0      # clipped


def test_policy_rejects_bad_shapes():
    with pytest.raises(ValueError):
        NumpyPolicy([np.zeros((3, 2)), np.zeros((2, 4))], [np.zeros(3), np.zeros(2)])
    policy = NumpyPolicy([np.zeros((2, 3))], [np.zeros(2)])
    with pytest.raises(ValueError):
        policy.act(np.zeros(5))


@pytest.mark.parametrize('weights, config', [(WEIGHTS, DriverConfig()), (MAP_WEIGHTS, MAP_CONFIG)])
def test_shipped_policy_matches_pytorch(weights, config):
    """The exporter saved what PyTorch computed for some observations. The
    NumPy forward pass used on the car has to give the same actions."""
    policy = NumpyPolicy.load(weights)
    assert policy.observation_size == config.observation_size
    observations, actions = reference_cases(weights)
    assert len(observations) >= 4
    for observation, action in zip(observations, actions):
        assert policy.act(observation) == pytest.approx(action, abs=1e-5)


def test_shipped_policy_steers_away_from_a_near_wall():
    policy = NumpyPolicy.load(WEIGHTS)
    config = DriverConfig()

    def steering(near_side):
        # A corridor 2 m wide with the car 0.4 m from one wall, heading along it.
        angles = np.linspace(-2.35, 2.35, 1080)
        left, right = (0.4, 1.6) if near_side == 'left' else (1.6, 0.4)
        with np.errstate(divide='ignore'):
            ranges = np.where(angles > 0, left / np.sin(angles), right / np.sin(-angles))
        ranges = np.clip(np.abs(ranges), 0.0, 30.0)
        return policy.act(build_observation(ranges, 3.0, [0.0, 0.0], config))[0]

    assert steering('left') < steering('right')   # positive steering is left


# --- the shipped policy, driving -------------------------------------------

@pytest.fixture(scope='module', params=['lidar', 'map'])
def spielberg_result(request):
    try:
        import gym  # noqa: F401
        import f110_gym  # noqa: F401
        available = os.path.exists(SPIELBERG + '.png')
    except ImportError:
        available = False
    if not available:
        if REQUIRE_SIM:
            pytest.fail('F1TENTH_REQUIRE_SIM=1 but f1tenth_gym is not installed')
        pytest.skip('f1tenth_gym not installed (run inside the Docker image)')
    from f1tenth_rl.evaluate import evaluate
    from f1tenth_rl.train import load_centerline
    centerline = load_centerline(os.path.join(RACELINE_CONFIG, 'spielberg_centerline.csv'))
    weights = MAP_WEIGHTS if request.param == 'map' else WEIGHTS
    result = evaluate(NumpyPolicy.load(weights), SPIELBERG, centerline, starts=8, laps=2)
    brief = {k: v for k, v in result.items() if k != 'episodes'}
    print(f"\nppo_gym_spielberg[{request.param}]: {brief}")
    return result


def test_shipped_policy_laps_spielberg_cleanly_from_every_start(spielberg_result):
    failed = [e for e in spielberg_result['episodes'] if not e['clean']]
    assert not failed, failed


def test_shipped_policy_is_quick(spielberg_result):
    # Follow the gap, the other lidar-only driver, needs about 75 s.
    assert spielberg_result['flying_lap_worst_s'] < 60.0
