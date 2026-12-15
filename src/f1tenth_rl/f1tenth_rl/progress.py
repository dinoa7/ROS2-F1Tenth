"""Measure how far round a closed track the car has driven."""
import numpy as np


class Progress:
    """Tracks distance along a closed centerline, in metres, across laps."""

    def __init__(self, centerline, window=40):
        self.points = np.asarray(centerline, dtype=np.float64)[:, :2]
        if len(self.points) < 3:
            raise ValueError('centerline needs at least 3 points')
        segment = np.linalg.norm(np.roll(self.points, -1, axis=0) - self.points, axis=1)
        self.arc = np.concatenate(([0.0], np.cumsum(segment)[:-1]))
        self.length = float(segment.sum())
        self.window = min(window, len(self.points))
        self.index = 0
        self.total = 0.0
        self._s = 0.0

    def _nearest(self, x, y, candidates):
        delta = self.points[candidates] - (x, y)
        return int(candidates[np.argmin(np.einsum('ij,ij->i', delta, delta))])

    def reset(self, x, y):
        """Start measuring from this position."""
        self.index = self._nearest(x, y, np.arange(len(self.points)))
        self._s = self.arc[self.index]
        self.total = 0.0

    def update(self, x, y):
        """Move to (x, y). Returns the distance gained (negative if going backwards)."""
        count = len(self.points)
        candidates = (self.index + np.arange(-self.window // 4, self.window)) % count
        self.index = self._nearest(x, y, candidates)
        s = self.arc[self.index]
        gained = s - self._s
        # Crossing the start line jumps by a whole lap: undo that.
        if gained < -0.5 * self.length:
            gained += self.length
        elif gained > 0.5 * self.length:
            gained -= self.length
        self._s = s
        self.total += gained
        return float(gained)

    @property
    def laps(self):
        return self.total / self.length

    def offset(self, x, y):
        """Distance from (x, y) to the nearest centerline point found last."""
        return float(np.hypot(*(self.points[self.index] - (x, y))))

    def pose(self, index):
        """(x, y, heading) of the centerline at `index`."""
        index %= len(self.points)
        ahead = self.points[(index + 1) % len(self.points)]
        here = self.points[index]
        return float(here[0]), float(here[1]), float(np.arctan2(*(ahead - here)[::-1]))
