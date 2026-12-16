"""Python vs C++ pure pursuit latency benchmark.

    ros2 run f1tenth_bringup pure_pursuit_benchmark
    ros2 run f1tenth_bringup pure_pursuit_benchmark --markdown results.md

Two measurements, both on the same recorded poses and waypoints:

1. Callback time. How long one odometry callback takes to turn a pose into
   a drive command, with the DDS publish excluded on both sides. This is the
   controller's own cost.
2. End to end. The real nodes are launched one at a time; a probe publishes
   an Odometry message and times how long until the matching drive command
   comes back. This includes DDS, the executor and (for the Python node) the
   interpreter, so it is what the car actually experiences. The probe itself
   is a Python node, and its overhead is included equally in both rows.
"""
import argparse
import json
import os
import platform
import statistics
import sys
import time

from ament_index_python.packages import get_package_share_directory

from f1tenth_bringup.pure_pursuit_compare import (
    make_poses, Params, PythonReplay, time_cpp)
from f1tenth_bringup.sim_harness import ManagedProcess


def summarize(samples_ns):
    ordered = sorted(samples_ns)
    count = len(ordered)

    def percentile(p):
        return ordered[min(count - 1, int(p / 100.0 * count))] / 1000.0

    return {
        'samples': count,
        'median_us': round(percentile(50), 3),
        'mean_us': round(statistics.fmean(ordered) / 1000.0, 3),
        'p99_us': round(percentile(99), 3),
        'max_us': round(ordered[-1] / 1000.0, 3),
    }


def callback_benchmark(waypoints, poses, params, repeats):
    cpp = time_cpp(waypoints, poses, params, repeats=repeats)
    python = PythonReplay(waypoints, params)
    try:
        python_times = python.time(poses, repeats=repeats)
    finally:
        python.close()
    return {'python': summarize(python_times), 'cpp': summarize(cpp)}


def end_to_end(package, executable, waypoints, poses, params, warmup=200):
    """Launch one real node and time odometry-in to drive-out for every pose."""
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry

    odom_topic = '/benchmark/odom'
    command = ['ros2', 'run', package, executable] + params.as_ros_args(waypoints) + [
        '-p', f'odom_topic:={odom_topic}', '-r', 'drive:=/benchmark/drive']
    samples = []
    with ManagedProcess(command):
        rclpy.init()
        node = rclpy.create_node('latency_probe')
        received = []
        publisher = node.create_publisher(Odometry, odom_topic, 10)
        node.create_subscription(
            AckermannDriveStamped, '/benchmark/drive',
            lambda msg: received.append(time.perf_counter_ns()), 10)
        try:
            deadline = time.monotonic() + 15.0
            while publisher.get_subscription_count() == 0 or node.count_publishers(
                    '/benchmark/drive') == 0:
                rclpy.spin_once(node, timeout_sec=0.1)
                if time.monotonic() > deadline:
                    raise RuntimeError(f'{package} {executable} did not come up')
            time.sleep(0.5)  # let discovery settle

            for i, pose in enumerate(poses):
                msg = Odometry()
                msg.pose.pose.position.x = pose[0]
                msg.pose.pose.position.y = pose[1]
                msg.pose.pose.orientation.z = pose[2]
                msg.pose.pose.orientation.w = pose[3]
                received.clear()
                start = time.perf_counter_ns()
                publisher.publish(msg)
                timeout = time.monotonic() + 1.0
                while not received and time.monotonic() < timeout:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if not received:
                    raise RuntimeError(f'{executable}: no drive command for pose {i}')
                if i >= warmup:
                    samples.append(received[0] - start)
                time.sleep(0.002)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    return summarize(samples)


def machine_description():
    cpu = platform.processor() or platform.machine()
    try:
        with open('/proc/cpuinfo') as f:
            for line in f:
                if line.startswith('model name'):
                    cpu = line.split(':', 1)[1].strip()
                    break
    except OSError:
        pass
    return f'{cpu}, {os.cpu_count()} cores, {platform.system()} {platform.release()}'


def to_markdown(results):
    def row(label, r):
        return (f"| {label} | {r['median_us']:.2f} | {r['mean_us']:.2f} | "
                f"{r['p99_us']:.2f} | {r['samples']} |")

    def ratio(a, b):
        return f"{a['median_us'] / b['median_us']:.1f}x" if b['median_us'] > 0 else 'n/a'

    cb, e2e = results['callback'], results['end_to_end']
    lines = [
        f"Machine: {results['machine']}",
        '',
        '| Callback only (no DDS) | median (us) | mean (us) | p99 (us) | samples |',
        '|---|---|---|---|---|',
        row('Python node', cb['python']),
        row('C++ port', cb['cpp']),
        '',
        f"C++ is {ratio(cb['python'], cb['cpp'])} faster per callback (median).",
        '',
        '| Odometry in to drive out, real nodes | median (us) | mean (us) | p99 (us) | samples |',
        '|---|---|---|---|---|',
        row('Python node', e2e['python']),
        row('C++ port', e2e['cpp']),
        '',
        f"C++ is {ratio(e2e['python'], e2e['cpp'])} faster end to end (median), "
        'with the Python probe overhead included in both rows.',
    ]
    return '\n'.join(lines) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    default_track = os.path.join(
        get_package_share_directory('f1tenth_bringup'), 'config', 'levine_waypoints.csv')
    parser.add_argument('--waypoints', default=default_track)
    parser.add_argument('--poses', type=int, default=2000, help='poses per pass')
    parser.add_argument('--repeats', type=int, default=20, help='passes for the callback timing')
    parser.add_argument('--markdown', help='also write the tables to this file')
    parser.add_argument('--json', help='also write raw numbers to this file')
    args = parser.parse_args(argv)

    params = Params()
    poses = make_poses(args.waypoints, count=args.poses)
    results = {
        'machine': machine_description(),
        'waypoints': os.path.basename(args.waypoints),
        'callback': callback_benchmark(args.waypoints, poses, params, args.repeats),
        'end_to_end': {
            'python': end_to_end(
                'pure_pursuit', 'pure_pursuit_exe', args.waypoints, poses, params),
            'cpp': end_to_end(
                'pure_pursuit_cpp', 'pure_pursuit_cpp_exe', args.waypoints, poses, params),
        },
    }
    markdown = to_markdown(results)
    print(markdown)
    if args.markdown:
        with open(args.markdown, 'w') as f:
            f.write(markdown)
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(results, f, indent=2)
    return 0


if __name__ == '__main__':
    sys.exit(main())
