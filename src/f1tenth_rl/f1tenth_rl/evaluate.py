"""Score a trained policy in f1tenth_gym, faster than real time.

    ros2 run f1tenth_rl evaluate_ppo --weights ppo_spielberg.npz --starts 20

From each of `--starts` evenly spaced start points the car has to drive
`--laps` laps without touching a wall. Prints one JSON summary.

With --map and no --centerline the centerline is extracted from the map
(needs --start, a pose on the track), which is how a track the policy never
trained on is scored.
"""
import argparse
import json
import sys

import numpy as np

from f1tenth_rl.env import RaceCore
from f1tenth_rl.observation import config_for
from f1tenth_rl.policy import NumpyPolicy
from f1tenth_rl.train import (
    centerline_from_map, default_centerline, load_centerline, SPIELBERG_MAP)


def run_episode(core, policy, start_index, laps, time_limit):
    """Drive from one start. Returns a dict with what happened."""
    observation = core.reset(start_index)
    step_time = 0.01 * core.action_repeat
    lap_marks = []
    top_speed = 0.0
    crashed = False
    while core.steps * step_time < time_limit:
        observation, _, crashed, _ = core.step(policy.act(observation))
        top_speed = max(top_speed, core.speed)
        while core.progress.laps >= len(lap_marks) + 1:
            lap_marks.append(core.steps * step_time)
        if crashed or len(lap_marks) >= laps:
            break
    lap_times = np.diff([0.0] + lap_marks).tolist()
    return {
        'start_index': int(start_index),
        'clean': bool(not crashed and len(lap_marks) >= laps),
        'crashed': bool(crashed),
        'laps_completed': round(core.progress.laps, 2),
        'lap_times': [round(t, 2) for t in lap_times],
        'top_speed': round(top_speed, 2),
    }


def evaluate(policy, map_path, centerline, starts=20, laps=2, map_ext='.png', time_limit=None):
    core = RaceCore(map_path, centerline, map_ext=map_ext, random_start=False,
                    max_steps=10 ** 9, config=config_for(policy.observation_size))
    if time_limit is None:
        time_limit = laps * core.progress.length / 2.0   # averaging under 2 m/s is a fail
    indices = np.linspace(0, len(centerline), starts, endpoint=False).astype(int)
    episodes = [run_episode(core, policy, i, laps, time_limit) for i in indices]
    # Lap 1 starts from standstill; later laps are flying laps.
    flying = [t for e in episodes if e['clean'] for t in e['lap_times'][1:]]
    return {
        'track_length_m': round(core.progress.length, 1),
        'starts': starts,
        'clean_runs': sum(e['clean'] for e in episodes),
        'crashes': sum(e['crashed'] for e in episodes),
        'timeouts': sum(not e['crashed'] and not e['clean'] for e in episodes),
        'flying_lap_mean_s': round(float(np.mean(flying)), 2) if flying else None,
        'flying_lap_best_s': round(float(np.min(flying)), 2) if flying else None,
        'flying_lap_worst_s': round(float(np.max(flying)), 2) if flying else None,
        'top_speed': max(e['top_speed'] for e in episodes),
        'episodes': episodes,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--weights', required=True)
    parser.add_argument('--map', default=SPIELBERG_MAP, help='map path without extension')
    parser.add_argument('--map-ext', default='.png')
    parser.add_argument('--centerline', default=None, help='CSV with x, y columns')
    parser.add_argument('--start', type=float, nargs=3, default=None, metavar=('X', 'Y', 'YAW'),
                        help='extract the centerline from the map, starting here')
    parser.add_argument('--starts', type=int, default=20)
    parser.add_argument('--laps', type=int, default=2)
    parser.add_argument('--brief', action='store_true', help='leave out the per-run details')
    args = parser.parse_args(argv)

    if args.start is not None:
        centerline = centerline_from_map(args.map, *args.start)
    else:
        centerline = load_centerline(args.centerline or default_centerline())
    summary = evaluate(NumpyPolicy.load(args.weights), args.map, centerline,
                       args.starts, args.laps, args.map_ext)
    if args.brief:
        del summary['episodes']
    print(json.dumps(summary, indent=2))
    return 0 if summary['clean_runs'] == args.starts else 1


if __name__ == '__main__':
    sys.exit(main())
