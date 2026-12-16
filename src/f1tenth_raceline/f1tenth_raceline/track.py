"""Turn an occupancy map of a closed circuit into a centerline with widths.

The centerline is the ridge of the distance-to-wall field: the set of points
that are as far from both walls as they can be. Starting on the track, the
walk looks at an arc of candidate points a short step ahead, moves to the one
furthest from any wall, and repeats until the loop closes. Only looking ahead
is what gets it round hairpins without turning back on itself.
"""
from dataclasses import dataclass
import math
import os

import numpy as np
import yaml


class OccupancyMap:
    """A ROS map (yaml + image). A cell is free if it is brighter than mid grey,
    the same rule f1tenth_gym uses for its lidar and collision model."""

    def __init__(self, free, resolution, origin_x, origin_y):
        self.free = np.asarray(free, dtype=bool)   # row 0 is the top of the image
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.height, self.width = self.free.shape
        self._field = None

    @classmethod
    def from_yaml(cls, yaml_path):
        from PIL import Image
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        image_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
        pixels = np.array(Image.open(image_path).convert('L'))
        return cls(pixels > 128, meta['resolution'], meta['origin'][0], meta['origin'][1])

    def is_free(self, x, y):
        col = int((x - self.origin_x) / self.resolution)
        row = self.height - 1 - int((y - self.origin_y) / self.resolution)
        if not (0 <= row < self.height and 0 <= col < self.width):
            return False
        return bool(self.free[row, col])

    def _distance_field(self):
        from scipy.ndimage import distance_transform_edt
        if self._field is None:
            self._field = distance_transform_edt(self.free) * self.resolution
        return self._field

    def clearance(self, points):
        """Distance from each (x, y) row of `points` to the nearest wall, any direction."""
        from scipy.ndimage import map_coordinates
        points = np.asarray(points, dtype=float)
        cols = (points[:, 0] - self.origin_x) / self.resolution - 0.5
        rows = self.height - 0.5 - (points[:, 1] - self.origin_y) / self.resolution
        return map_coordinates(self._distance_field(), [rows, cols], order=1, mode='nearest')

    def distance_to_wall(self, x, y, angle, max_distance=10.0, step=None):
        """Distance from (x, y) along `angle` to the first non-free cell."""
        step = step or self.resolution / 2.0
        dx, dy = math.cos(angle) * step, math.sin(angle) * step
        distance = 0.0
        while distance < max_distance:
            x += dx
            y += dy
            distance += step
            if not self.is_free(x, y):
                return distance
        return max_distance


@dataclass
class Track:
    """A closed centerline. All arrays have one row per point, no repeated end point."""

    center: np.ndarray       # (N, 2) x, y
    width_left: np.ndarray   # (N,) distance from the centerline to the left wall
    width_right: np.ndarray  # (N,) distance to the right wall

    def __len__(self):
        return len(self.center)


def closed_spacing(points):
    """Length of each segment i -> i + 1 of a closed polyline."""
    return np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)


def resample_closed(points, spacing):
    """Resample a closed polyline to (approximately) even `spacing`."""
    lengths = closed_spacing(points)
    total = float(lengths.sum())
    count = max(8, int(round(total / spacing)))
    cumulative = np.concatenate(([0.0], np.cumsum(lengths)))
    closed = np.vstack([points, points[:1]])
    targets = np.arange(count) * (total / count)
    return np.column_stack([
        np.interp(targets, cumulative, closed[:, 0]),
        np.interp(targets, cumulative, closed[:, 1]),
    ])


def smooth_closed(points, window):
    """Periodic moving average, `window` points wide."""
    if window <= 1:
        return points.copy()
    half = window // 2
    out = np.zeros_like(points)
    for shift in range(-half, half + 1):
        out += np.roll(points, shift, axis=0)
    return out / (2 * half + 1)


def headings(points):
    """Tangent direction at each point of a closed polyline (central differences)."""
    delta = np.roll(points, -1, axis=0) - np.roll(points, 1, axis=0)
    return np.arctan2(delta[:, 1], delta[:, 0])


def normals(points):
    """Unit normals pointing to the left of the direction of travel."""
    angle = headings(points)
    return np.column_stack([-np.sin(angle), np.cos(angle)])


def curvature(points):
    """Signed curvature (1/m, positive = turning left) of a closed polyline.

    Uses the circle through each point and its two neighbours, which stays
    accurate when the spacing is not perfectly even.
    """
    prev_pt = np.roll(points, 1, axis=0)
    next_pt = np.roll(points, -1, axis=0)
    a = points - prev_pt
    b = next_pt - points
    c = next_pt - prev_pt
    cross = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
    denominator = np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1) * np.linalg.norm(c, axis=1)
    return 2.0 * cross / np.maximum(denominator, 1e-12)


def _cast(occupancy, points, angles, max_distance):
    """Vectorised ray cast: distance from each point along its angle to a wall."""
    step = occupancy.resolution / 2.0
    x = points[:, 0].astype(float).copy()
    y = points[:, 1].astype(float).copy()
    dx, dy = np.cos(angles) * step, np.sin(angles) * step
    result = np.full(len(points), float(max_distance))
    active = np.ones(len(points), dtype=bool)
    distance = 0.0
    while distance < max_distance and active.any():
        x += dx
        y += dy
        distance += step
        col = np.floor((x - occupancy.origin_x) / occupancy.resolution).astype(int)
        row = occupancy.height - 1 - np.floor(
            (y - occupancy.origin_y) / occupancy.resolution).astype(int)
        inside = (row >= 0) & (row < occupancy.height) & (col >= 0) & (col < occupancy.width)
        free = np.zeros(len(points), dtype=bool)
        free[inside] = occupancy.free[row[inside], col[inside]]
        hit = active & ~free
        result[hit] = distance - step   # the last sample that was still free
        active &= free
    return result


def measure_widths(occupancy, points, max_width=10.0):
    """Ray cast to the wall on each side of every point."""
    angle = headings(points)
    left = _cast(occupancy, points, angle + math.pi / 2.0, max_width)
    right = _cast(occupancy, points, angle - math.pi / 2.0, max_width)
    return left, right


def measure_corridor(occupancy, points, margin, max_width=10.0):
    """Room on each side of every point before it is within `margin` of a wall.

    Unlike measure_widths this reads the distance-to-wall field, interpolated
    between cells, so the result varies smoothly along the line instead of
    jumping a whole map cell at a time, and it keeps the line `margin` away
    from walls in every direction, not just sideways.

    A point that is already too close to a wall gets a negative width on the
    side it has to move away from, so an optimiser that respects the widths
    moves it back out.
    """
    step = occupancy.resolution / 2.0
    offsets = np.arange(0.0, max_width + step, step)
    normal = normals(points)

    def first_crossing(sign):
        # clearance[i, k]: clearance of point i moved offsets[k] to this side.
        xs = points[:, 0, None] + sign * offsets[None, :] * normal[:, 0, None]
        ys = points[:, 1, None] + sign * offsets[None, :] * normal[:, 1, None]
        clearance = occupancy.clearance(
            np.column_stack([xs.ravel(), ys.ravel()])).reshape(xs.shape) - margin
        inside = clearance[:, 0] >= 0.0
        # First sample on the other side of the corridor edge from the start.
        changed = (clearance >= 0.0) != inside[:, None]
        index = np.where(changed.any(axis=1), changed.argmax(axis=1), len(offsets) - 1)
        rows = np.arange(len(points))
        before, after = clearance[rows, index - 1], clearance[rows, index]
        span = np.where(before != after, before - after, 1.0)
        fraction = np.where(before != after, before / span, 1.0)
        distance = offsets[index - 1] + np.clip(fraction, 0.0, 1.0) * step
        distance = np.where(changed.any(axis=1), distance, max_width)
        return distance, inside

    left, inside = first_crossing(+1.0)
    right, _ = first_crossing(-1.0)
    # Outside the corridor: `left` and `right` are distances to get back in.
    go_left = left <= right
    eps = 1e-3
    out_left = np.where(go_left, left + eps, -right)
    out_right = np.where(go_left, -left, right + eps)
    return np.where(inside, left, out_left), np.where(inside, right, out_right)


def extract_centerline(occupancy, start_x, start_y, start_yaw,
                       spacing=0.3, march_step=0.25, smooth_window=9, max_length=2000.0,
                       arc_half_angle=1.2, arc_candidates=49):
    """Walk round a closed circuit from the start pose and return its Track."""
    if not occupancy.is_free(start_x, start_y):
        raise ValueError(f'start pose ({start_x}, {start_y}) is inside a wall')

    def wall_distance(xs, ys):
        return occupancy.clearance(np.column_stack([xs, ys]))

    offsets = np.linspace(-arc_half_angle, arc_half_angle, arc_candidates)

    def step_along_ridge(x, y, yaw, radius):
        angles = yaw + offsets
        xs = x + radius * np.cos(angles)
        ys = y + radius * np.sin(angles)
        best = int(np.argmax(wall_distance(xs, ys)))
        return xs[best], ys[best], angles[best]

    # Slide sideways onto the ridge before starting.
    x, y, yaw = start_x, start_y, start_yaw
    sideways = np.linspace(-3.0, 3.0, 121)
    xs = x - sideways * math.sin(yaw)
    ys = y + sideways * math.cos(yaw)
    reachable = np.array([
        abs(s) <= (occupancy.distance_to_wall(x, y, yaw + math.copysign(math.pi / 2.0, s))
                   if s != 0.0 else 1.0)
        for s in sideways])
    distances = np.where(reachable, wall_distance(xs, ys), -1.0)
    best = int(np.argmax(distances))
    x, y = float(xs[best]), float(ys[best])

    points = [(x, y)]
    travelled = 0.0
    while travelled < max_length:
        x, y, yaw = step_along_ridge(x, y, yaw, march_step)
        travelled += march_step
        if not occupancy.is_free(x, y):
            raise RuntimeError(f'centerline walk ran into a wall at ({x:.2f}, {y:.2f})')
        if travelled > 20.0 * march_step and math.hypot(
                x - points[0][0], y - points[0][1]) < 1.5 * march_step:
            break
        points.append((float(x), float(y)))
    else:
        raise RuntimeError('centerline walk never returned to the start: not a closed circuit?')

    center = resample_closed(np.array(points), spacing)
    center = resample_closed(smooth_closed(center, smooth_window), spacing)
    left, right = measure_widths(occupancy, center)
    return Track(center, left, right)
