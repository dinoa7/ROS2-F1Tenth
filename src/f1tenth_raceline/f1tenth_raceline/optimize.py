"""Minimum-curvature racing line.

Every point of the line is allowed to slide sideways along the track normal
(positive = to the left of travel):

    p_i = c_i + alpha_i * n_i,    -(room on the right) <= alpha_i <= room on the left

Two linear least-squares problems in alpha are solved in turn, each repeated a
few times from the improved line because both are linearisations.

Stage 1, smoothing. Minimise the squared second differences of the points
themselves, p_{i-1} - 2 p_i + p_{i+1}. This penalises bending and, because it
also likes the points closer together, length. It is crude but it makes big
moves safely: from the centerline it finds the corner-cutting shape in two or
three solves. On its own it is biased towards the inside of every corner.

Stage 2, curvature. To first order, the curvature of the moved line is

    kappa_new = kappa + alpha'' + kappa^2 * alpha

where kappa is the curvature of the current line and '' is the second
derivative along it. The alpha'' term is the line bending as neighbouring
points move by different amounts; the kappa^2 term is the corner radius
changing as the line moves in or out. Minimising the sum of kappa_new^2 is the
real objective, but it is only trustworthy for small moves, so each solve is
limited to `max_step` sideways. Started from the centerline it gets stuck in a
worse line than when started from stage 1's result, which is why there are
two stages.
"""
import numpy as np
from scipy.optimize import lsq_linear
from scipy.sparse import lil_matrix, vstack

from f1tenth_raceline.track import (
    closed_spacing, curvature, measure_corridor, normals, resample_closed, Track)


def second_difference_matrix(count):
    """Periodic second-difference operator, (count x count), sparse."""
    matrix = lil_matrix((count, count))
    for i in range(count):
        matrix[i, (i - 1) % count] = 1.0
        matrix[i, i] = -2.0
        matrix[i, (i + 1) % count] = 1.0
    return matrix.tocsr()


def _bounds(track, margin, max_step=None):
    """Lower and upper limits on the sideways offset of every point.

    A bound can have the "wrong" sign: a point that is already closer than
    `margin` to the left wall gets a negative upper bound, which pushes it
    back out. Where the track is narrower than two margins, aim for the middle.
    """
    upper = track.width_left - margin
    lower = -(track.width_right - margin)
    if max_step is not None:
        upper = np.minimum(upper, np.maximum(max_step, lower + 1e-6))
        lower = np.maximum(lower, np.minimum(-max_step, upper - 1e-6))
    pinched = lower >= upper
    middle = 0.5 * (track.width_left - track.width_right)
    upper = np.where(pinched, middle + 1e-6, upper)
    lower = np.where(pinched, middle - 1e-6, lower)
    return lower, upper


def _solve(a, b, bounds):
    # Dense is fine here (a few thousand points) and much faster than the
    # iterative sparse solver on these badly conditioned problems.
    return lsq_linear(a, b, bounds=bounds, method='trf', lsq_solver='exact').x


def solve_smoothing_offsets(track, margin, max_step=None):
    """Stage 1: offsets that minimise the second differences of the points.

    Assumes evenly spaced points. Returns (alpha, normals).
    """
    normal = normals(track.center)
    d2 = second_difference_matrix(len(track))
    # Residuals: x rows then y rows of D2 (c + N alpha).
    a = vstack([d2.multiply(normal[:, 0]), d2.multiply(normal[:, 1])]).toarray()
    b = -np.concatenate([d2 @ track.center[:, 0], d2 @ track.center[:, 1]])
    return _solve(a, b, _bounds(track, margin, max_step)), normal


def solve_curvature_offsets(track, margin, max_step=None):
    """Stage 2: offsets that minimise the linearised curvature of the line.

    Assumes evenly spaced points. Returns (alpha, normals).
    """
    kappa = curvature(track.center)
    spacing = float(np.mean(closed_spacing(track.center)))
    a = second_difference_matrix(len(track)).toarray() / spacing ** 2 + np.diag(kappa ** 2)
    return _solve(a, -kappa, _bounds(track, margin, max_step)), normals(track.center)


def minimum_curvature_line(track, occupancy=None, margin=0.6, iterations=4,
                           refine_iterations=4, max_step=0.3, spacing=None):
    """Optimise `track`'s centerline into a minimum-curvature line.

    `margin` is how close the line may come to a wall: half the car's width
    plus room for the tracking error of whatever follows the line.
    `iterations` smoothing solves are followed by `refine_iterations`
    curvature solves of at most `max_step` metres each.

    With an `occupancy` map the room on each side is re-measured from the
    map's distance-to-wall field after every solve, which keeps the line
    `margin` away from walls in every direction, including a wall it is
    approaching at an angle. Without a map the widths in `track` are updated
    analytically, which is exact while the offsets are small.

    Returns a Track whose `center` is the racing line and whose widths are the
    room left on each side.
    """
    spacing = spacing or float(np.mean(closed_spacing(track.center)))
    if occupancy is not None:
        # Half a cell of slack absorbs the map's own discretisation.
        map_margin = margin + 0.5 * occupancy.resolution
        left, right = measure_corridor(occupancy, track.center, map_margin)
        current = Track(track.center, left, right)
        solve_margin = 0.0
    else:
        current = track
        solve_margin = margin
    stages = [(solve_smoothing_offsets, None)] * iterations
    stages += [(solve_curvature_offsets, max_step)] * refine_iterations
    for solve, step_limit in stages:
        alpha, normal = solve(current, solve_margin, step_limit)
        moved = current.center + alpha[:, None] * normal
        # Both solves assume even spacing.
        resampled = resample_closed(moved, spacing)
        if occupancy is not None:
            left, right = measure_corridor(occupancy, resampled, map_margin)
        else:
            left, right = _carry_widths(
                moved, current.width_left - alpha, current.width_right + alpha, resampled)
        current = Track(resampled, left, right)
    return current


def _carry_widths(old_points, old_left, old_right, new_points):
    """Nearest-neighbour transfer of widths onto resampled points."""
    left = np.empty(len(new_points))
    right = np.empty(len(new_points))
    for i, point in enumerate(new_points):
        nearest = int(np.argmin(np.sum((old_points - point) ** 2, axis=1)))
        left[i] = old_left[nearest]
        right[i] = old_right[nearest]
    return left, right


def summarize(points):
    """Length and curvature statistics of a closed line."""
    kappa = curvature(points)
    lengths = closed_spacing(points)
    return {
        'length_m': float(lengths.sum()),
        'max_curvature': float(np.max(np.abs(kappa))),
        'mean_abs_curvature': float(np.mean(np.abs(kappa))),
        'curvature_squared_integral': float(np.sum(kappa ** 2 * lengths)),
    }
