"""Start and stop a simulator session from Python (used by the tests)."""
import os
import signal
import subprocess
import time

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

MAPS_DIR = '/sim_ws/src/f1tenth_gym_ros/maps'
LEVINE = os.path.join(MAPS_DIR, 'levine')
SPIELBERG = os.path.join(MAPS_DIR, 'Spielberg_map')
# Pose on the Spielberg start straight, pointing along it.
SPIELBERG_START = {'sx': 0.0, 'sy': 0.0, 'stheta': 0.276}


def simulator_available():
    """Whether the f1tenth_gym_ros bridge and its maps are installed here."""
    try:
        get_package_share_directory('f1tenth_gym_ros')
    except PackageNotFoundError:
        return False
    return os.path.exists(LEVINE + '.yaml')


class ManagedProcess:
    """A subprocess in its own process group that is always cleaned up."""

    def __init__(self, command, log_path=None):
        self.command = command
        self._log = open(log_path, 'w') if log_path else subprocess.DEVNULL
        self.process = subprocess.Popen(
            command, stdout=self._log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop(self):
        if self.process.poll() is None:
            for sig, wait in ((signal.SIGINT, 5.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
                try:
                    os.killpg(self.process.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.process.wait(timeout=wait)
                    break
                except subprocess.TimeoutExpired:
                    continue
        # ros2 launch children occasionally outlive the group leader.
        try:
            os.killpg(self.process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        if self._log is not subprocess.DEVNULL:
            self._log.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.stop()


def launch_race(log_path=None, settle=4.0, **launch_args):
    """Run race_launch.py with the given launch arguments, e.g. controller='gap_follow'."""
    launch_args.setdefault('sim', 'headless')
    command = ['ros2', 'launch', 'f1tenth_bringup', 'race_launch.py']
    command += [f'{name}:={value}' for name, value in launch_args.items()]
    process = ManagedProcess(command, log_path)
    time.sleep(settle)  # the simulator JIT-compiles its lidar model on start up
    return process


def publish_constant_drive(speed, topic='/drive_raw', rate=50):
    """Publish a fixed straight-ahead speed command, like a stuck throttle."""
    return ManagedProcess([
        'ros2', 'topic', 'pub', '-r', str(rate), topic,
        'ackermann_msgs/msg/AckermannDriveStamped',
        f'{{drive: {{speed: {speed}, steering_angle: 0.0}}}}'])
