"""Build a centerline and a minimum-curvature racing line from a map.

    ros2 run f1tenth_raceline generate_raceline \\
        --map /sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map.yaml \\
        --start 0.0 0.0 0.276 --output-dir ./lines

Writes centerline.csv and raceline.csv (columns x, y, speed, then the room to
the wall on the left and right of each point) and prints the
predicted lap time of each under the same vehicle limits. With --plot it also
draws both lines over the map.
"""
import argparse
import json
import os
import sys

from f1tenth_raceline.optimize import minimum_curvature_line, summarize
from f1tenth_raceline.track import extract_centerline, measure_widths, OccupancyMap
from f1tenth_raceline.velocity import lap_time, speed_profile, VehicleLimits


def write_line(path, points, speed, left, right):
    """x, y, speed, then the distance to the wall on the left and on the right."""
    with open(path, 'w') as f:
        f.write('x,y,speed,room_left,room_right\n')
        for (x, y), v, a, b in zip(points, speed, left, right):
            f.write(f'{x:.4f},{y:.4f},{v:.4f},{a:.3f},{b:.3f}\n')


def plot(map_yaml, lines, path):
    """Draw the lines over the map image: centerline grey, racing line coloured by speed."""
    from PIL import Image, ImageDraw
    import yaml
    with open(map_yaml) as f:
        meta = yaml.safe_load(f)
    image = Image.open(os.path.join(os.path.dirname(map_yaml), meta['image'])).convert('RGB')
    draw = ImageDraw.Draw(image)
    resolution, (origin_x, origin_y) = meta['resolution'], meta['origin'][:2]

    def to_pixel(point):
        return ((point[0] - origin_x) / resolution,
                image.size[1] - 1 - (point[1] - origin_y) / resolution)

    centre = [to_pixel(p) for p in lines['centerline'][0]]
    draw.line(centre + centre[:1], fill=(150, 150, 150), width=2)
    points, speed, _ = lines['raceline']
    low, high = float(speed.min()), float(speed.max())
    pixels = [to_pixel(p) for p in points]
    for i, start in enumerate(pixels):
        # Red where the car is slow, green where it is flat out.
        t = (speed[i] - low) / max(high - low, 1e-9)
        colour = (int(230 * (1.0 - t)), int(170 * t), 40)
        draw.line([start, pixels[(i + 1) % len(pixels)]], fill=colour, width=4)
    # Crop to the track.
    xs, ys = zip(*(centre + pixels))
    pad = 40
    box = (max(0, int(min(xs)) - pad), max(0, int(min(ys)) - pad),
           min(image.size[0], int(max(xs)) + pad), min(image.size[1], int(max(ys)) + pad))
    image.crop(box).save(path)


def build(map_yaml, start, margin=0.6, spacing=0.3, limits=VehicleLimits()):
    """Returns {'centerline': (points, speed, stats), 'raceline': (...)}."""
    occupancy = OccupancyMap.from_yaml(map_yaml)
    track = extract_centerline(occupancy, start[0], start[1], start[2], spacing=spacing)
    line = minimum_curvature_line(
        track, occupancy=occupancy, margin=margin, spacing=spacing)
    out = {}
    for name, points in (('centerline', track.center), ('raceline', line.center)):
        speed = speed_profile(points, limits)
        stats = summarize(points)
        stats['predicted_lap_time_s'] = lap_time(points, speed)
        stats['top_speed'] = float(speed.max())
        stats['min_speed'] = float(speed.min())
        out[name] = (points, speed, stats)
        stats['min_wall_distance'] = float(occupancy.clearance(points).min())
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--map', required=True, help='map yaml file')
    parser.add_argument('--start', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                        metavar=('X', 'Y', 'YAW'), help='a pose on the track')
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--margin', type=float, default=0.6,
                        help='closest the line may come to a wall (m): '
                             'half the car plus tracking error')
    parser.add_argument('--spacing', type=float, default=0.3, help='point spacing (m)')
    parser.add_argument('--plot', metavar='FILE.png', help='also draw the lines over the map')
    parser.add_argument('--v-max', type=float, default=VehicleLimits.v_max)
    parser.add_argument('--a-lat', type=float, default=VehicleLimits.a_lat)
    parser.add_argument('--a-accel', type=float, default=VehicleLimits.a_accel)
    parser.add_argument('--a-brake', type=float, default=VehicleLimits.a_brake)
    args = parser.parse_args(argv)

    limits = VehicleLimits(args.v_max, args.a_lat, args.a_accel, args.a_brake)
    lines = build(args.map, args.start, args.margin, args.spacing, limits)
    os.makedirs(args.output_dir, exist_ok=True)
    report = {}
    occupancy = OccupancyMap.from_yaml(args.map)
    for name, (points, speed, stats) in lines.items():
        left, right = measure_widths(occupancy, points)
        write_line(os.path.join(args.output_dir, f'{name}.csv'), points, speed, left, right)
        report[name] = stats
    if args.plot:
        plot(args.map, lines, args.plot)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
