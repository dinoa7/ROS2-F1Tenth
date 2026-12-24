"""Training and evaluation environment around f1tenth_gym.

Needs f1tenth_gym (and gymnasium for training). Not imported by the ROS node.

One episode: the car is placed somewhere on the track, pointing along it, and
drives until it touches a wall or the time runs out. The reward each step is
the distance gained along the centerline, minus a small charge for changing
the steering, with a one-off penalty for a crash.
"""
import numpy as np

from f1tenth_rl.observation import build_observation, DriverConfig, to_command, TrackView
from f1tenth_rl.progress import Progress


class RaceCore:
    """The simulator plus observation, reward and lap counting. Plain Python."""

    def __init__(self, map_path, centerline, map_ext='.png', config=DriverConfig(),
                 action_repeat=2, max_steps=3000, crash_penalty=5.0,
                 steering_penalty=0.05, random_start=True, seed=0):
        import gym  # the old gym API, which is what f1tenth_gym uses
        self.sim = gym.make(
            'f110_gym:f110-v0', map=map_path, map_ext=map_ext, num_agents=1)
        self.config = config
        self.progress = Progress(centerline)
        # Only the map-position driver is told where it is on the track.
        self.track = TrackView(centerline, config) if config.lookahead else None
        self.action_repeat = action_repeat       # simulator steps (10 ms) per decision
        self.max_steps = max_steps
        self.crash_penalty = crash_penalty
        self.steering_penalty = steering_penalty
        self.random_start = random_start
        self.rng = np.random.default_rng(seed)
        self.steps = 0
        self.last_action = np.zeros(2)
        self.state = None

    def _observe(self):
        features = None
        if self.track is not None:
            features = self.track.features(*self.position, float(self.state['poses_theta'][0]))
        return build_observation(
            self.state['scans'][0], self.state['linear_vels_x'][0], self.last_action,
            self.config, features)

    @property
    def position(self):
        return float(self.state['poses_x'][0]), float(self.state['poses_y'][0])

    @property
    def speed(self):
        return float(self.state['linear_vels_x'][0])

    def reset(self, start_index=None):
        if start_index is None:
            start_index = int(self.rng.integers(len(self.progress.points))) \
                if self.random_start else 0
        x, y, heading = self.progress.pose(start_index)
        if self.random_start:
            # A little sideways and heading error so it learns to recover.
            side = self.rng.uniform(-0.3, 0.3)
            x, y = x - side * np.sin(heading), y + side * np.cos(heading)
            heading += self.rng.uniform(-0.2, 0.2)
        self.state, _, _, _ = self.sim.reset(np.array([[x, y, heading]]))
        self.progress.reset(x, y)
        self.steps = 0
        self.last_action = np.zeros(2)
        return self._observe()

    def step(self, action):
        """Returns (observation, reward, crashed, timed_out)."""
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        steering, speed = to_command(action, self.config)
        crashed = False
        for _ in range(self.action_repeat):
            self.state, _, _, _ = self.sim.step(np.array([[steering, speed]]))
            if self.state['collisions'][0]:
                crashed = True
                break
        reward = self.progress.update(*self.position)
        reward -= self.steering_penalty * abs(action[0] - self.last_action[0])
        if crashed:
            reward -= self.crash_penalty
        self.last_action = action
        self.steps += 1
        return self._observe(), float(reward), crashed, self.steps >= self.max_steps


def make_gymnasium_env(**core_args):
    """Wrap RaceCore in the gymnasium API that Stable-Baselines3 expects."""
    import gymnasium

    class RaceEnv(gymnasium.Env):
        def __init__(self):
            self.core = RaceCore(**core_args)
            size = self.core.config.observation_size
            self.observation_space = gymnasium.spaces.Box(-1.0, 1.5, (size,), np.float32)
            self.action_space = gymnasium.spaces.Box(-1.0, 1.0, (2,), np.float32)

        def reset(self, seed=None, options=None):
            if seed is not None:
                self.core.rng = np.random.default_rng(seed)
            return self.core.reset(), {}

        def step(self, action):
            observation, reward, crashed, timed_out = self.core.step(action)
            return observation, reward, crashed, timed_out, {'laps': self.core.progress.laps}

    return RaceEnv()
