"""What the policy sees and what it controls.

This file is shared by the training environment and the ROS node, so the
network gets exactly the same numbers on the car as it did in training.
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

    @property
    def observation_size(self):
        return self.beams + 3   # lidar, speed, last steering, last speed command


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


def build_observation(ranges, speed, last_action, config=DriverConfig()):
    """The network's input: downsampled lidar, speed, and the previous action.

    `last_action` is the previous network output, both entries in [-1, 1].
    """
    observation = np.empty(config.observation_size, dtype=np.float32)
    observation[:config.beams] = downsample_scan(ranges, config)
    observation[config.beams] = np.clip(speed / config.max_speed, -1.0, 1.5)
    observation[config.beams + 1:] = np.clip(last_action, -1.0, 1.0)
    return observation


def to_command(action, config=DriverConfig()):
    """Network output in [-1, 1]^2 -> (steering angle in rad, speed in m/s)."""
    steer, throttle = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
    steering = float(steer) * config.max_steering
    span = config.max_speed - config.min_speed
    speed = config.min_speed + 0.5 * (float(throttle) + 1.0) * span
    return steering, speed
