"""Tests for the racing line pipeline on small drawn tracks with known answers."""
import math
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import numpy as np
from PIL import Image, ImageDraw
import pytest

from f1tenth_raceline import generate
from f1tenth_raceline.optimize import (
    minimum_curvature_line, second_difference_matrix, summarize)
from f1tenth_raceline.track import (
    closed_spacing, curvature, extract_centerline, measure_corridor, measure_widths,
    normals, OccupancyMap, resample_closed, smooth_closed, Track)
from f1tenth_raceline.velocity import lap_time, speed_profile, VehicleLimits

RESOLUTION = 0.05


def ring_map(inner=4.0, outer=6.0, size=14.0):
    """A circular track centred on the world origin."""
    pixels = int(size / RESOLUTION)
    image = Image.new('L', (pixels, pixels), 0)
    draw = ImageDraw.Draw(image)
    centre = pixels / 2.0
    for radius, colour in ((outer, 255), (inner, 0)):
        r = radius / RESOLUTION
        draw.ellipse([centre - r, centre - r, centre + r, centre + r], fill=colour)
    free = np.array(image) > 128
    return OccupancyMap(free, RESOLUTION, -size / 2.0, -size / 2.0)


def rounded_rectangle_image(length=24.0, height=14.0, width=2.4, border=1.0):
    size = (int((length + 2 * border) / RESOLUTION), int((height + 2 * border) / RESOLUTION))
    image = Image.new('L', size, 0)
    draw = ImageDraw.Draw(image)
    b = border / RESOLUTION
    w = width / RESOLUTION
    draw.rounded_rectangle([b, b, size[0] - b, size[1] - b], radius=3.0 / RESOLUTION, fill=255)
    draw.rounded_rectangle(
        [b + w, b + w, size[0] - b - w, size[1] - b - w], radius=0.6 / RESOLUTION, fill=0)
    return image


def rounded_rectangle_map():
    """A 24 m x 14 m circuit, 2.4 m wide, with four 90 degree corners.

    World origin is the bottom-left corner of the image, so the middle of the
    bottom straight is at about (13, 2.2).
    """
    return OccupancyMap(np.array(rounded_rectangle_image()) > 128, RESOLUTION, 0.0, 0.0)


RECTANGLE_START = (13.0, 2.2, 0.0)


@pytest.fixture(scope='module')
def rectangle():
    occupancy = rounded_rectangle_map()
    return occupancy, extract_centerline(occupancy, *RECTANGLE_START)


@pytest.fixture(scope='module')
def rectangle_line(rectangle):
    occupancy, track = rectangle
    return minimum_curvature_line(track, occupancy=occupancy, margin=0.4)


def circle_points(radius, count):
    angle = np.arange(count) * 2.0 * math.pi / count
    return np.column_stack([radius * np.cos(angle), radius * np.sin(angle)])


# --- map -------------------------------------------------------------------

def test_map_free_cells_and_ray_cast():
    occupancy = ring_map()
    assert occupancy.is_free(5.0, 0.0)
    assert not occupancy.is_free(0.0, 0.0)       # infield
    assert not occupancy.is_free(6.5, 0.0)       # outside the track
    assert not occupancy.is_free(100.0, 0.0)     # off the image
    assert occupancy.distance_to_wall(5.0, 0.0, 0.0) == pytest.approx(1.0, abs=0.1)
    assert occupancy.distance_to_wall(5.0, 0.0, math.pi) == pytest.approx(1.0, abs=0.1)


def test_map_clearance():
    occupancy = ring_map()
    clearance = occupancy.clearance(np.array([[5.0, 0.0], [5.5, 0.0], [0.0, -4.5]]))
    assert clearance == pytest.approx([1.0, 0.5, 0.5], abs=0.08)


def test_corridor_is_the_room_left_after_the_margin():
    occupancy = ring_map(inner=4.0, outer=6.0)
    points = circle_points(5.2, 60)          # counter-clockwise, 0.2 m outside the middle
    left, right = measure_corridor(occupancy, points, margin=0.3)
    # Left is inwards: 1.2 m to the inner wall, less the margin. Right: 0.8 less the margin.
    assert left == pytest.approx(np.full(60, 0.9), abs=0.08)
    assert right == pytest.approx(np.full(60, 0.5), abs=0.08)


def test_corridor_gives_a_negative_width_to_a_point_that_is_too_close():
    occupancy = ring_map(inner=4.0, outer=6.0)
    points = circle_points(5.9, 60)          # 0.1 m from the outer wall, margin is 0.3
    left, right = measure_corridor(occupancy, points, margin=0.3)
    # It has to move about 0.2 m left (inwards) to be legal again.
    assert right == pytest.approx(np.full(60, -0.2), abs=0.08)
    assert np.all(left > -right)


def test_map_loads_from_yaml(tmp_path):
    rounded_rectangle_image().save(tmp_path / 'track.png')
    (tmp_path / 'track.yaml').write_text(
        'image: track.png\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.45\nfree_thresh: 0.196\n')
    occupancy = OccupancyMap.from_yaml(str(tmp_path / 'track.yaml'))
    assert occupancy.resolution == 0.05
    assert occupancy.is_free(*RECTANGLE_START[:2])
    assert not occupancy.is_free(13.0, 8.0)  # infield


# --- geometry --------------------------------------------------------------

def test_curvature_of_a_circle_is_one_over_radius():
    assert curvature(circle_points(4.0, 100)) == pytest.approx(np.full(100, 0.25), rel=1e-3)
    # Clockwise is negative.
    assert curvature(circle_points(4.0, 100)[::-1]) == pytest.approx(np.full(100, -0.25), rel=1e-3)


def test_normals_point_left_of_travel():
    points = circle_points(5.0, 90)             # counter-clockwise: left is inwards
    inward = -points / 5.0
    assert np.sum(normals(points) * inward, axis=1) == pytest.approx(np.ones(90), abs=1e-6)


def test_resample_gives_even_spacing_and_keeps_the_shape():
    uneven = circle_points(5.0, 400)[np.r_[0:200:1, 200:400:7]]
    even = resample_closed(uneven, 0.25)
    spacing = closed_spacing(even)
    assert spacing.max() - spacing.min() < 0.02
    assert np.linalg.norm(even, axis=1) == pytest.approx(np.full(len(even), 5.0), abs=0.05)


def test_smoothing_preserves_a_closed_loop_centroid():
    points = circle_points(5.0, 100) + 3.0
    assert smooth_closed(points, 9).mean(axis=0) == pytest.approx([3.0, 3.0])
    assert smooth_closed(points, 1) == pytest.approx(points)


def test_second_difference_of_a_straight_line_is_zero_away_from_the_seam():
    d2 = second_difference_matrix(10)
    result = d2 @ np.arange(10.0)
    assert result[1:-1] == pytest.approx(np.zeros(8))


# --- centerline ------------------------------------------------------------

def test_centerline_of_a_ring_is_the_middle_circle():
    occupancy = ring_map(inner=4.0, outer=6.0)
    track = extract_centerline(occupancy, 5.3, 0.0, math.pi / 2.0)
    radius = np.linalg.norm(track.center, axis=1)
    assert radius == pytest.approx(np.full(len(track), 5.0), abs=0.1)
    assert closed_spacing(track.center).sum() == pytest.approx(2.0 * math.pi * 5.0, rel=0.02)
    assert track.width_left == pytest.approx(np.full(len(track), 1.0), abs=0.15)
    assert track.width_right == pytest.approx(np.full(len(track), 1.0), abs=0.15)
    # Started heading +y at +x, so counter-clockwise: positive curvature.
    assert np.median(curvature(track.center)) == pytest.approx(0.2, abs=0.03)


def test_centerline_follows_the_start_heading():
    occupancy = ring_map()
    track = extract_centerline(occupancy, 5.0, 0.0, -math.pi / 2.0)
    assert np.median(curvature(track.center)) < 0.0   # clockwise


def test_centerline_of_the_rectangle_stays_in_the_middle(rectangle):
    occupancy, track = rectangle
    # 2.4 m wide track: the middle is 1.2 m from each wall, less where the
    # smoothing rounds the four corners.
    clearance = occupancy.clearance(track.center)
    assert clearance.min() > 0.8
    assert np.median(clearance) == pytest.approx(1.2, abs=0.1)
    # Perimeter of the mid-line: a 21.6 x 11.6 rectangle with rounded corners.
    length = closed_spacing(track.center).sum()
    assert 58.0 < length < 66.4


def test_centerline_rejects_a_start_inside_a_wall():
    with pytest.raises(ValueError):
        extract_centerline(ring_map(), 0.0, 0.0, 0.0)


# --- optimiser -------------------------------------------------------------

def test_racing_line_on_a_ring_is_the_biggest_circle_that_fits():
    occupancy = ring_map(inner=4.0, outer=6.0)
    track = extract_centerline(occupancy, 5.0, 0.0, math.pi / 2.0)
    line = minimum_curvature_line(
        track, occupancy=occupancy, margin=0.3, refine_iterations=10)
    radius = np.linalg.norm(line.center, axis=1)
    # The smoothing stage alone would hug the inner wall (shorter); the
    # curvature stage has to carry the line all the way to the outside.
    assert radius.mean() == pytest.approx(6.0 - 0.3, abs=0.08)
    assert radius.max() < 6.0 - 0.3 + RESOLUTION


def test_racing_line_respects_the_wall_margin(rectangle, rectangle_line):
    occupancy, _ = rectangle
    assert occupancy.clearance(rectangle_line.center).min() >= 0.4


def test_racing_line_has_less_curvature_than_the_centerline(rectangle, rectangle_line):
    _, track = rectangle
    before, after = summarize(track.center), summarize(rectangle_line.center)
    assert after['curvature_squared_integral'] < 0.6 * before['curvature_squared_integral']
    assert after['max_curvature'] < 0.75 * before['max_curvature']


def test_racing_line_uses_the_width_of_the_track(rectangle, rectangle_line):
    occupancy, _ = rectangle
    # Cutting corners means getting close to the walls somewhere: within
    # 0.15 m of the margin, where the centerline never gets within 0.8 m.
    assert occupancy.clearance(rectangle_line.center).min() < 0.55


def test_racing_line_is_predicted_faster(rectangle, rectangle_line):
    _, track = rectangle
    limits = VehicleLimits()
    centre_time = lap_time(track.center, speed_profile(track.center, limits))
    line_time = lap_time(rectangle_line.center, speed_profile(rectangle_line.center, limits))
    assert line_time < 0.97 * centre_time


def test_racing_line_keeps_even_spacing_and_direction(rectangle, rectangle_line):
    _, track = rectangle
    spacing = closed_spacing(rectangle_line.center)
    assert spacing.max() - spacing.min() < 0.03
    # Same direction of travel as the centerline (counter-clockwise here).
    assert np.sum(curvature(rectangle_line.center) * spacing) == pytest.approx(
        2.0 * math.pi, rel=0.05)
    assert np.sum(curvature(track.center) * closed_spacing(track.center)) > 0.0


def test_optimiser_without_a_map_respects_the_given_widths():
    # A square-ish loop described only by a centerline and widths.
    centre = resample_closed(np.array([[0, 0], [20, 0], [20, 12], [0, 12]], float), 0.4)
    centre = resample_closed(smooth_closed(centre, 5), 0.4)
    track = Track(centre, np.full(len(centre), 1.0), np.full(len(centre), 1.0))
    line = minimum_curvature_line(track, margin=0.3, iterations=1, refine_iterations=0)
    # After one solve every point has moved at most (width - margin) sideways.
    nearest = np.array([np.min(np.linalg.norm(centre - p, axis=1)) for p in line.center])
    assert nearest.max() <= 0.7 + 0.05
    assert summarize(line.center)['max_curvature'] < summarize(centre)['max_curvature']


def test_a_wider_margin_gives_a_slower_line(rectangle):
    occupancy, track = rectangle
    limits = VehicleLimits()
    times = []
    for margin in (0.3, 0.8):
        line = minimum_curvature_line(track, occupancy=occupancy, margin=margin)
        times.append(lap_time(line.center, speed_profile(line.center, limits)))
    assert times[0] < times[1]


# --- speed profile ---------------------------------------------------------

def test_speed_on_a_circle_is_the_cornering_limit():
    limits = VehicleLimits(v_max=20.0, a_lat=5.0)
    points = circle_points(5.0, 200)
    speed = speed_profile(points, limits)
    assert speed == pytest.approx(np.full(200, math.sqrt(5.0 * 5.0)), rel=1e-3)
    assert lap_time(points, speed) == pytest.approx(2.0 * math.pi * 5.0 / 5.0, rel=1e-2)


def test_speed_is_capped_at_v_max():
    speed = speed_profile(circle_points(100.0, 400), VehicleLimits(v_max=4.0))
    assert speed == pytest.approx(np.full(400, 4.0))


def test_speed_profile_respects_every_limit(rectangle_line):
    limits = VehicleLimits(v_max=8.0, a_lat=6.0, a_accel=5.0, a_brake=6.0)
    points = rectangle_line.center
    speed = speed_profile(points, limits)
    assert speed.max() <= limits.v_max + 1e-9
    assert np.all(speed ** 2 * np.abs(curvature(points)) <= limits.a_lat * (1 + 1e-6))
    # Longitudinal acceleration between neighbours: (v1^2 - v0^2) / (2 ds).
    ds = closed_spacing(points)
    accel = (np.roll(speed, -1) ** 2 - speed ** 2) / (2.0 * ds)
    assert accel.max() <= limits.a_accel * (1 + 1e-6)
    assert accel.min() >= -limits.a_brake * (1 + 1e-6)
    # And the profile is not trivially slow: it brakes for corners and uses the straights.
    assert speed.max() > 1.2 * speed.min()


def test_more_grip_means_a_shorter_lap(rectangle_line):
    points = rectangle_line.center
    slow = lap_time(points, speed_profile(points, VehicleLimits(a_lat=4.0)))
    fast = lap_time(points, speed_profile(points, VehicleLimits(a_lat=8.0)))
    assert fast < slow


# --- command line and shipped lines ---------------------------------------

def read_line(path):
    with open(path) as f:
        assert f.readline().strip() == 'x,y,speed,room_left,room_right'
        return np.loadtxt(f, delimiter=',')


def test_generate_writes_both_lines(tmp_path, capsys):
    rounded_rectangle_image().save(tmp_path / 'track.png')
    (tmp_path / 'track.yaml').write_text(
        'image: track.png\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n')
    out = tmp_path / 'lines'
    code = generate.main([
        '--map', str(tmp_path / 'track.yaml'), '--start', '13.0', '2.2', '0.0',
        '--output-dir', str(out), '--plot', str(tmp_path / 'lines.png')])
    assert code == 0
    assert Image.open(tmp_path / 'lines.png').size[0] > 100
    assert 'predicted_lap_time_s' in capsys.readouterr().out
    centre, line = read_line(out / 'centerline.csv'), read_line(out / 'raceline.csv')
    assert centre.shape[1] == 5 and line.shape[1] == 5
    # 2.4 m wide track: left room plus right room is the width (on the straights).
    assert np.median(centre[:, 3] + centre[:, 4]) == pytest.approx(2.4, abs=0.1)
    assert lap_time(line[:, :2], line[:, 2]) < lap_time(centre[:, :2], centre[:, 2])


def shipped(name):
    here = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'config')
    try:
        share = os.path.join(get_package_share_directory('f1tenth_raceline'), 'config')
    except PackageNotFoundError:
        share = here
    path = os.path.join(share, name)
    return path if os.path.exists(path) else os.path.join(here, name)


def test_shipped_spielberg_lines_are_consistent():
    """The CSVs in config/ are what the simulator test drives. Check they are
    closed loops whose speeds obey the default limits, and that the racing
    line is the smoother and faster of the two."""
    limits = VehicleLimits()
    centre = read_line(shipped('spielberg_centerline.csv'))
    line = read_line(shipped('spielberg_raceline.csv'))
    for data in (centre, line):
        points, speed = data[:, :2], data[:, 2]
        spacing = closed_spacing(points)
        assert spacing.max() < 0.35            # includes the closing segment
        assert speed.max() <= limits.v_max + 1e-3
        assert np.all(speed ** 2 * np.abs(curvature(points)) <= limits.a_lat * 1.02)
    assert summarize(line[:, :2])['max_curvature'] < summarize(centre[:, :2])['max_curvature']
    assert lap_time(line[:, :2], line[:, 2]) < lap_time(centre[:, :2], centre[:, 2]) - 1.0


def test_shipped_spielberg_lines_match_the_map_if_it_is_installed():
    map_yaml = '/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map.yaml'
    if not os.path.exists(map_yaml):
        pytest.skip('Spielberg map not installed (it ships with the simulator image)')
    occupancy = OccupancyMap.from_yaml(map_yaml)
    line = read_line(shipped('spielberg_raceline.csv'))
    centre = read_line(shipped('spielberg_centerline.csv'))
    assert occupancy.clearance(line[:, :2]).min() >= 0.6
    assert occupancy.clearance(centre[:, :2]).min() >= 0.8
    left, right = measure_widths(occupancy, centre[:, :2])
    assert np.median(np.abs(left - right)) < 0.1   # the centerline really is central
