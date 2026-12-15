"""Speed profile for a closed line, from a simple point-mass model.

Three limits, applied in the order a racing driver thinks about them:

1. cornering: lateral acceleration v^2 * |curvature| may not exceed a_lat;
2. braking: working backwards from each corner, the car can only shed speed
   at a_brake, so it has to be slow enough early enough;
3. traction: working forwards, it can only gain speed at a_accel.
"""
from dataclasses import dataclass

import numpy as np

from f1tenth_raceline.track import closed_spacing, curvature


@dataclass(frozen=True)
class VehicleLimits:
    v_max: float = 8.0     # m/s
    a_lat: float = 6.0     # m/s^2, cornering
    a_accel: float = 5.0   # m/s^2, traction
    a_brake: float = 6.0   # m/s^2, braking (positive number)


def speed_profile(points, limits=VehicleLimits()):
    """Fastest speed at every point of a closed line that respects `limits`."""
    kappa = np.abs(curvature(points))
    ds = closed_spacing(points)  # ds[i] is the distance from point i to i + 1
    count = len(points)
    speed = np.minimum(limits.v_max, np.sqrt(limits.a_lat / np.maximum(kappa, 1e-9)))

    # Two trips round the loop so the limits wrap across the start line.
    for _ in range(2):
        for i in range(count - 1, -1, -1):        # braking, backwards
            nxt = (i + 1) % count
            speed[i] = min(speed[i], np.sqrt(speed[nxt] ** 2 + 2.0 * limits.a_brake * ds[i]))
        for i in range(count):                    # traction, forwards
            nxt = (i + 1) % count
            speed[nxt] = min(speed[nxt], np.sqrt(speed[i] ** 2 + 2.0 * limits.a_accel * ds[i]))
    return speed


def lap_time(points, speed):
    """Time to drive one lap of a closed line at the given speed profile."""
    ds = closed_spacing(points)
    average = 0.5 * (speed + np.roll(speed, -1))
    return float(np.sum(ds / np.maximum(average, 1e-6)))
