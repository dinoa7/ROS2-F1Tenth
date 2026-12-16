"""Occupancy map helper: how far is a pose from the nearest wall?

Used by the simulator tests to decide, independently of the simulator's own
collision flag, whether the car touched anything.
"""
import os

import numpy as np
import yaml

# Footprint of the F1TENTH car as modelled by f1tenth_gym (metres).
CAR_LENGTH = 0.58
CAR_WIDTH = 0.31
# f1tenth_gym tests for collisions with the body box centred on the lidar,
# which the bridge places this far ahead of base_link (the odometry pose).
BODY_CENTER_OFFSET = 0.275


class TrackMap:
    """A ROS map (yaml + image) with a precomputed distance-to-wall field."""

    def __init__(self, yaml_path):
        # Imported here so that tools which never load a map do not need them.
        from PIL import Image
        from scipy.ndimage import distance_transform_edt

        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        image_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
        pixels = np.array(Image.open(image_path).convert('L'), dtype=np.float64)
        self.resolution = float(meta['resolution'])
        self.origin_x = float(meta['origin'][0])
        self.origin_y = float(meta['origin'][1])
        self.height = pixels.shape[0]
        # Same rule as the simulator's own collision and lidar model:
        # anything darker than mid grey is a wall.
        self.free = pixels > 128.0
        self.distance = distance_transform_edt(self.free) * self.resolution

    def _cell(self, x, y):
        col = int((x - self.origin_x) / self.resolution)
        row = self.height - 1 - int((y - self.origin_y) / self.resolution)
        return row, col

    def clearance(self, x, y):
        """Distance in metres from a map point to the nearest wall (0 if inside one)."""
        row, col = self._cell(x, y)
        if not (0 <= row < self.distance.shape[0] and 0 <= col < self.distance.shape[1]):
            return 0.0
        return float(self.distance[row, col])

    def footprint_clearance(self, x, y, yaw):
        """Smallest clearance over base_link and the four corners of the body."""
        cos_yaw, sin_yaw = np.cos(yaw), np.sin(yaw)
        best = self.clearance(x, y)
        for dx in (BODY_CENTER_OFFSET - CAR_LENGTH / 2.0, BODY_CENTER_OFFSET + CAR_LENGTH / 2.0):
            for dy in (-CAR_WIDTH / 2.0, CAR_WIDTH / 2.0):
                px = x + dx * cos_yaw - dy * sin_yaw
                py = y + dx * sin_yaw + dy * cos_yaw
                best = min(best, self.clearance(px, py))
        return best
