"""Train the PPO driver and export it for the NumPy policy.

    ros2 run f1tenth_rl train_ppo --output ./ppo_spielberg.npz
    ros2 run f1tenth_rl train_ppo --observation map --output ./ppo_spielberg_map.npz

Trains on Spielberg by default. Pass --track more than once to train on
several tracks at the same time.

A checkpoint is written every --checkpoint-every decisions as
<output>_<decisions>.npz. Score them with evaluate_ppo before choosing one:
the last policy is not always the best.

Needs stable-baselines3 (and so PyTorch), which the normal image does not
have: use `docker compose run --rm train`.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

from f1tenth_rl.observation import DriverConfig, MAP_CONFIG

SPIELBERG_MAP = '/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map'
# (map path without extension, a pose on the track: x, y, yaw)
DEFAULT_TRACKS = [(SPIELBERG_MAP, 0.0, 0.0, 0.276)]


def load_centerline(path):
    return np.loadtxt(path, delimiter=',', skiprows=1)[:, :2]


def default_centerline():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(
        get_package_share_directory('f1tenth_raceline'), 'config', 'spielberg_centerline.csv')


def centerline_from_map(map_path, x, y, yaw):
    """Extract a track's centerline from its map, starting at a pose on it."""
    from f1tenth_raceline.track import extract_centerline, OccupancyMap
    occupancy = OccupancyMap.from_yaml(map_path + '.yaml')
    return extract_centerline(occupancy, x, y, yaw).center


def export(model, path, observations, metadata):
    """Write the policy's weights, and reference outputs for the parity test."""
    import torch
    policy = model.policy
    layers = [m for m in policy.mlp_extractor.policy_net if isinstance(m, torch.nn.Linear)]
    layers.append(policy.action_net)
    arrays = {'layers': np.array(len(layers))}
    for i, layer in enumerate(layers):
        arrays[f'w{i}'] = layer.weight.detach().cpu().numpy().astype(np.float64)
        arrays[f'b{i}'] = layer.bias.detach().cpu().numpy().astype(np.float64)
    actions, _ = model.predict(observations, deterministic=True)
    arrays['reference_observations'] = observations.astype(np.float32)
    arrays['reference_actions'] = actions.astype(np.float64)
    arrays['metadata'] = np.array(json.dumps(metadata))
    np.savez(path, **arrays)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--track', nargs=4, action='append', metavar=('MAP', 'X', 'Y', 'YAW'),
                        help='map path without extension and a pose on the track; '
                             'repeat for several tracks (default: Spielberg)')
    parser.add_argument('--observation', choices=('lidar', 'map'), default='lidar',
                        help="'map' also tells the policy where it is on the track")
    parser.add_argument('--steps', type=int, default=3_000_000, help='decisions to train for')
    parser.add_argument('--envs', type=int, default=8, help='simulators run in parallel')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--output', required=True, help='.npz file to write')
    parser.add_argument('--checkpoint-every', type=int, default=500_000)
    args = parser.parse_args(argv)

    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor
    import torch

    from f1tenth_rl.env import make_gymnasium_env

    tracks = [(t[0], float(t[1]), float(t[2]), float(t[3])) for t in args.track] \
        if args.track else DEFAULT_TRACKS
    centerlines = [centerline_from_map(*track) for track in tracks]
    config = MAP_CONFIG if args.observation == 'map' else DriverConfig()

    def factory(rank):
        # The parallel simulators are shared out evenly between the tracks.
        which = rank % len(tracks)

        def make():
            return make_gymnasium_env(
                map_path=tracks[which][0], centerline=centerlines[which], config=config,
                seed=args.seed + rank)
        return make

    torch.manual_seed(args.seed)
    torch.set_num_threads(max(1, os.cpu_count() // 2))
    env = VecMonitor(SubprocVecEnv([factory(i) for i in range(args.envs)]))
    model = PPO(
        'MlpPolicy', env, seed=args.seed, verbose=0,
        n_steps=1024, batch_size=512, n_epochs=10, learning_rate=3e-4,
        gamma=0.99, gae_lambda=0.95, clip_range=0.2, ent_coef=0.0,
        policy_kwargs={'net_arch': {'pi': [128, 128], 'vf': [128, 128]},
                       'log_std_init': -0.7})

    started = time.time()
    stem = os.path.splitext(args.output)[0]

    def save(tag, steps, observations):
        export(model, f'{stem}{tag}.npz', np.asarray(observations), {
            'steps': int(steps), 'seed': args.seed,
            'tracks': [os.path.basename(t[0]) for t in tracks],
            'beams': config.beams, 'max_speed': config.max_speed,
            'observation': args.observation, 'lookahead': list(config.lookahead)})

    class Report(BaseCallback):
        def __init__(self):
            super().__init__()
            self.next_checkpoint = args.checkpoint_every

        def _on_step(self):
            return True

        def _on_rollout_end(self):
            episodes = list(self.model.ep_info_buffer)
            if episodes:
                print(json.dumps({
                    'steps': self.num_timesteps,
                    'minutes': round((time.time() - started) / 60.0, 1),
                    'mean_reward': round(float(np.mean([e['r'] for e in episodes])), 1),
                    'mean_length': round(float(np.mean([e['l'] for e in episodes])), 0),
                }), flush=True)
            if self.num_timesteps >= self.next_checkpoint:
                self.next_checkpoint += args.checkpoint_every
                # Training is not monotonic: a later policy can be worse than an
                # earlier one. Every checkpoint is a complete, drivable policy,
                # so score them with evaluate_ppo and keep the best.
                save(f'_{self.num_timesteps}', self.num_timesteps, self.model._last_obs)

    model.learn(total_timesteps=args.steps, callback=Report())
    save('', args.steps, env.reset())
    env.close()
    print(f'wrote {args.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
