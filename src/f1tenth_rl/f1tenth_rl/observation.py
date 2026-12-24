"""What the policy sees and what it controls.

This file is shared by the training environment and the ROS node, so the
network gets exactly the same numbers on the car as it did in training.

There are two kinds of driver. The lidar-only one sees the scan, its speed
and its last action. The map-position one (`MAP_CONFIG`) sees the same, plus
where it is on the track: how far off the centerline, how far its heading is
from the track's, and how the track bends over the next 30 m.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DriverConfig:
    beams: int = 108            # lidar readings fed to the network
    max_range: float = 10.0     # m, longer readings are clipped to this
    max_speed: float = 8.0      # m/s, top of the speed command
    min_speed: float = 1.0      # m/s, bottom of the speed command
    max_steering: float = 0.4189  # rad, the car's steering limit
    # Map-position driver only: distances ahead on the centerline (m) at which
    # the policy is told the track's direction. Empty means lidar only.
    lookahead: tuple = ()
    max_offset: float = 1.5     # m, sideways distance from the centerline that maps to 1

    @property
    def track_size(self):
        """Inputs that come from the map: offset, heading error, and the bends ahead."""
        return 2 + len(self.lookahead) if self.lookahead else 0

    @property
    def observation_size(self):
        # lidar, speed, last steering, last speed command, then the map inputs
        return self.beams + 3 + self.track_size


MAP_CONFIG = DriverConfig(lookahead=(2.0, 4.0, 6.0, 8.0, 10.0, 13.0, 16.0, 20.0, 25.0, 30.0))


def config_for(observation_size):
    """The driver configuration a policy with this many inputs was trained with."""
    for config in (DriverConfig(), MAP_CONFIG):
        if config.observation_size == observation_size:
            return config
    raise ValueError(f'no driver configuration has {observation_size} inputs')


def _wrap(angle):
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


class TrackView:
    """Where the car is relative to a closed centerline, as network inputs."""

    def __init__(self, centerline, config=MAP_CONFIG):
        if not config.lookahead:
            raise ValueError('this configuration does not use the map')
        self.config = config
        self.points = np.asarray(centerline, dtype=np.float64)[:, :2]
        if len(self.points) < 3:
            raise ValueError('centerline needs at least 3 points')
        step = np.roll(self.points, -1, axis=0) - self.points
        length = np.linalg.norm(step, axis=1)
        self.heading = np.arctan2(step[:, 1], step[:, 0])
        self.arc = np.concatenate(([0.0], np.cumsum(length)[:-1]))
        self.length = float(length.sum())

    def features(self, x, y, yaw):
        """[offset to the left of the centerline, heading error, bend at each
        lookahead distance], all scaled to about [-1, 1]."""
        delta = np.array([x, y]) - self.points
        index = int(np.argmin(np.einsum('ij,ij->i', delta, delta)))
        heading = self.heading[index]
        left = -np.sin(heading) * delta[index, 0] + np.cos(heading) * delta[index, 1]
        ahead = (self.arc[index] + np.asarray(self.config.lookahead)) % self.length
        ahead_index = np.minimum(np.searchsorted(self.arc, ahead), len(self.points) - 1)
        features = np.empty(self.config.track_size)
        features[0] = left / self.config.max_offset
        features[1] = _wrap(yaw - heading) / (0.5 * np.pi)
        features[2:] = _wrap(self.heading[ahead_index] - heading) / np.pi
        return np.clip(features, -1.0, 1.0)


def downsample_scan(ranges, config=DriverConfig()):
    """Reduce a scan to `config.beams` values in [0, 1].

    Each value is the closest reading in its slice of the scan, so a thin
    obstacle cannot fall between the beams that are kept. Readings that are
    not finite (no return) count as maximum range.
    """
    ranges = np.asarray(ranges, dtype=np.float64)
    if ranges.size < config.beams:
        raise ValueError(f'scan has {ranges.size} beams, need at least {config.beams}')
    ranges = np.where(np.isfinite(ranges), ranges, config.max_range)
    ranges = np.clip(ranges, 0.0, config.max_range)
    edges = np.linspace(0, ranges.size, config.beams + 1).astype(int)
    closest = np.minimum.reduceat(ranges, edges[:-1])
    return closest / config.max_range


def build_observation(ranges, speed, last_action, config=DriverConfig(), track_features=None):
    """The network's input: downsampled lidar, speed, and the previous action.

    `last_action` is the previous network output, both entries in [-1, 1].
    A map-position configuration also needs `track_features`, from
    `TrackView.features`.
    """
    if (track_features is None) != (config.track_size == 0):
        raise ValueError('track features are needed by map-position configurations only')
    observation = np.empty(config.observation_size, dtype=np.float32)
    observation[:config.beams] = downsample_scan(ranges, config)
    observation[config.beams] = np.clip(speed / config.max_speed, -1.0, 1.5)
    observation[config.beams + 1:config.beams + 3] = np.clip(last_action, -1.0, 1.0)
    if track_features is not None:
        observation[config.beams + 3:] = track_features
    return observation


def to_command(action, config=DriverConfig()):
    """Network output in [-1, 1]^2 -> (steering angle in rad, speed in m/s)."""
    steer, throttle = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
    steering = float(steer) * config.max_steering
    span = config.max_speed - config.min_speed
    speed = config.min_speed + 0.5 * (float(throttle) + 1.0) * span
    return steering, speed
