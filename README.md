# F1TENTH Autonomous Racing Stack (ROS 2)

[![CI](https://github.com/dinoa7/ROS2-F1Tenth/actions/workflows/ci.yml/badge.svg)](https://github.com/dinoa7/ROS2-F1Tenth/actions/workflows/ci.yml)

A ROS 2 Humble workspace for a 1/10 scale autonomous race car: automatic
emergency braking, wall following, follow-the-gap and pure pursuit, written in
C++ with unit tests, plus a Docker simulator setup in which every controller is
tested by actually driving laps.

<p>
  <img src="ros2.png" alt="The F1TENTH car on the class track" width="300">
  <img src="ros22.png" alt="The F1TENTH car between cardboard obstacles" width="300">
</p>

## Where this came from

ROS2 F1tenth was a racing group. We competed against other people in our class.
Our group consisted of 4 people. They would give us a certain type of
navigation to develop, then during the races we would have a short amount of
time to tune our cars and race again. Our group consistently won.

The class covered the standard F1TENTH progression: automatic emergency
braking, wall following, follow-the-gap and pure pursuit. Only the Python pure
pursuit code and its waypoint file survived from the car. In 2026 I rebuilt the
rest as one tested workspace. The table below says exactly which is which.

| Package | What it does | Language | Origin |
|---|---|---|---|
| `pure_pursuit` | Waypoint following | Python | Original coursework, raced on the car |
| `visualize_waypoints` | Waypoint markers for RViz | Python | Original coursework |
| `src/launch`, `src/waypoints.csv` | Launch files and the class track | | Original coursework |
| `f1tenth_aeb` | Automatic emergency braking from time-to-collision | C++ | Rebuilt in 2026 |
| `f1tenth_wall_follow` | PID wall following | C++ | Rebuilt in 2026 |
| `f1tenth_gap_follow` | Follow-the-gap with disparity extension | C++ | Rebuilt in 2026 |
| `pure_pursuit_cpp` | C++ port of `pure_pursuit`, same parameters and topics | C++ | New in 2026 |
| `f1tenth_bringup` | Launch, tuning, simulator tests, benchmark | Python | New in 2026 |

The rebuilt controllers are tuned and tested in the
[f1tenth_gym](https://github.com/f1tenth/f1tenth_gym) simulator. They have not
been run on the physical car. See
[What is and is not verified](#what-is-and-is-not-verified).

## Quick start

You need Docker. Nothing else has to be installed.

```bash
git clone https://github.com/dinoa7/ROS2-F1Tenth.git
cd ROS2-F1Tenth

# Build the image and run every test, including the simulator laps (several minutes)
docker compose run --rm test

# Python vs C++ pure pursuit latency benchmark
docker compose run --rm benchmark
```

To watch the car drive, start the simulator with RViz in a browser:

```bash
docker compose up -d sim novnc
# open http://localhost:8080/vnc.html
docker compose exec sim bash
ros2 launch f1tenth_bringup race_launch.py controller:=pure_pursuit_cpp sim:=gui
```

`race_launch.py` is the single entry point:

| Argument | Values | Default |
|---|---|---|
| `controller` | `gap_follow`, `wall_follow`, `pure_pursuit`, `pure_pursuit_cpp`, `none` | `gap_follow` |
| `sim` | `none` (real car), `headless`, `gui` | `none` |
| `aeb` | `true` puts emergency braking between the controller and `/drive` | `false` |
| `aeb_latch` | `true` holds the brake until `/aeb_node/reset` is called | `true` |
| `params_file` | controller parameters | `f1tenth_bringup/config/controllers.yaml` |
| `waypoints_path` | pure pursuit waypoints | Levine loop |
| `odom_topic`, `scan_topic` | input topics | `/ego_racecar/odom`, `/scan` |

Each controller also has its own launch file with every parameter exposed, for
example `ros2 launch f1tenth_gap_follow gap_follow_launch.py max_speed:=3.0`.

## How it works

```
                      /scan                    /drive_raw             /drive
 lidar ───────────────┬──────► controller ──────────────► aeb_node ──────────► VESC / sim
                      │        (one of four)                 ▲
 odometry ────────────┼──────────────────────────────────────┘
 (/ego_racecar/odom)  └─ pure pursuit uses odometry, the reactive ones use the scan
```

All of the maths lives in header-only C++ with no ROS dependency
(`ttc.hpp`, `wall_follow.hpp`, `gap_follow.hpp`, `pure_pursuit_core.hpp`). The
nodes are thin wrappers that read parameters and move messages. That split is
what makes the unit tests possible without a running ROS graph.

### Automatic emergency braking (`f1tenth_aeb`)

For every lidar beam, time to collision is `range / (speed * cos(angle))`.
Beams that are opening are skipped, so a wall beside the car never triggers it
and the same formula works in reverse. If the smallest TTC stays under
`ttc_threshold` (0.4 s) for `trigger_count` consecutive scans, the node drops
the controller's commands and publishes zero speed. The brake is latched by
default: a stopped car has infinite TTC, so without the latch a controller that
is still asking for speed would drive at the obstacle again.

### Wall following (`f1tenth_wall_follow`)

Two beams on one side give the angle to the wall and the distance to it, and
the PID acts on where the car will be `lookahead` metres on, not where it is
now. Three additions keep it stable at lidar rates and in a real hallway: a
low-pass filter on the derivative, a clamp on the error so an open doorway does
not cause a dive, and a front guard that turns toward the open side when a wall
is dead ahead.

### Follow the gap (`f1tenth_gap_follow`)

Crop the scan to the front 180 degrees and smooth it, widen every obstacle edge
by half the car's width (disparity extension), blank a safety bubble around the
closest point, take the widest remaining gap and aim at the middle of its
deepest part. A side guard cancels any turn toward a wall that is right beside
the car, which is what stops the tail clipping the inside of a corner. Speed
scales with clearance ahead and with how hard the car is steering.

### Pure pursuit (`pure_pursuit` and `pure_pursuit_cpp`)

The Python node is the one that raced. It interpolates the waypoints to 10 per
metre, picks the furthest one inside an adaptive look-ahead circle, and steers
on the curvature to it, slowing down and shortening the look-ahead as the turn
tightens. The C++ package is a line-for-line port. Where the original does
something unusual the port does the same and says so in a comment, because the
goal was identical behaviour, proven by test, not a rewrite.

`f1tenth_bringup` also has `record_waypoints`, which builds a waypoint file by
watching any controller drive a lap and optionally centres the line between the
walls.

## Test results

`docker compose run --rm test` runs all of this. Lap times are from one run on
a 4 core cloud VM and vary by a few tenths of a second between runs.

| Check | What it proves | Result |
|---|---|---|
| `f1tenth_aeb` gtest | TTC maths, debounce, latch, hysteresis | 12 tests pass |
| `f1tenth_wall_follow` gtest | Geometry, PID, guards, convergence on a bicycle model | 23 tests pass |
| `f1tenth_gap_follow` gtest | Each pipeline stage, symmetry, edge cases | 25 tests pass |
| `pure_pursuit_cpp` gtest | Waypoint building, steering, full loop on a bicycle model | 16 tests pass |
| Parity test | C++ port and Python node agree on 12,000 poses over 2 tracks and 3 tunings | Largest steering difference 1.1e-16 rad |
| Wall follow in the simulator | Clean lap of the Levine hallway (60 m) | 45.6 s |
| Follow the gap in the simulator | Clean lap of the Spielberg circuit (333 m) | 75.6 s, top speed 5 m/s |
| Pure pursuit (Python) in the simulator | Clean lap of Levine | 22.6 s |
| Pure pursuit (C++) in the simulator | Clean lap of Levine | 22.6 s |
| AEB, stuck throttle at a wall at 3 m/s | Car stops and the latched brake holds | Stops 0.5 m short |
| Same run without AEB | The scenario really is a crash | Hits the wall, as expected |
| Pure pursuit lap with AEB in the loop | No false triggers | Clean lap |

"Clean" is judged from the map, not by the controller: the test tracks the
car's body outline against the occupancy grid for the whole lap and fails on
any contact.

## Python vs C++ pure pursuit

`docker compose run --rm benchmark` replays the same 2,000 poses through both.

Measured in the Docker image on a 4 core Intel Xeon at 2.3 GHz (a cloud VM). Times are in microseconds.

| Callback only (no DDS) | median (us) | mean (us) | p99 (us) | samples |
|---|---|---|---|---|
| Python node | 8.89 | 11.02 | 29.01 | 40000 |
| C++ port | 0.09 | 0.11 | 0.18 | 40000 |

C++ is 99.9x faster per callback (median).

| Odometry in to drive out, real nodes | median (us) | mean (us) | p99 (us) | samples |
|---|---|---|---|---|
| Python node | 483.11 | 517.58 | 894.65 | 1800 |
| C++ port | 275.29 | 297.00 | 655.43 | 1800 |

C++ is 1.8x faster end to end (median), with the Python probe overhead included in both rows.

The first table is the controller's own cost per odometry message. The second
is what the car experiences, with DDS and the executor included, and it is the
honest headline: the C++ node is faster end to end (between 1.5x and 1.8x
across repeated runs on this machine), but most of the latency in both is ROS
transport, not the control law. At a 50 Hz control loop either one has plenty
of headroom. Run it yourself, the numbers depend on the machine.

## Running on the car

The rebuilt nodes have only been run in simulation, so treat the parameters as
a starting point and begin slowly.

```bash
# on the car, after the usual F1TENTH driver stack (VESC, lidar, particle filter) is up
colcon build --packages-up-to f1tenth_bringup
source install/setup.bash

# the original pure pursuit, exactly as it was raced
cd src/launch
ros2 launch pure_pursuit_launch.py min_speed:=2.0 max_speed:=3.0 min_look_ahead:=1.5 max_look_ahead:=2.0

# or through the common launch file, with emergency braking in front of the motors
ros2 launch f1tenth_bringup race_launch.py controller:=pure_pursuit_cpp aeb:=true \
    odom_topic:=/pf/pose/odom waypoints_path:=$(pwd)/../waypoints.csv
```

## What is and is not verified

Verified by automated test in CI: everything in the results table.

Not verified:

- **Nothing new has run on the physical car.** Simulator physics are a good
  model of an F1TENTH car on a flat floor, but real lidar noise, latency and
  tyre grip will need retuning. AEB thresholds in particular should be checked
  at walking pace first.
- **RViz through noVNC** (`docker compose up sim novnc`). CI builds that image
  but nothing looks at the picture.
- **Wall following has little margin at one spot.** In the Levine map there is
  a shallow alcove in the left-hand corridor. The car drifts toward it and
  passes its far corner with about 0.1 m to spare. It does so consistently (30
  out of 30 offline simulator runs across different starts, speeds and scan
  rates), but it is the tightest moment in the test suite.
- **Follow the gap needs a closed circuit.** The Levine map has open-ended
  corridors, and a gap follower will happily drive out of one. It is tested on
  Spielberg.

## Repository layout

```
src/
  pure_pursuit/           original Python node
  visualize_waypoints/    original Python node
  launch/                 original launch files
  waypoints.csv           original class track
  f1tenth_aeb/            include/ (maths)  src/ (node)  test/ (gtest)  launch/
  f1tenth_wall_follow/    same layout
  f1tenth_gap_follow/     same layout
  pure_pursuit_cpp/       same layout, plus the offline replay tool
  f1tenth_bringup/        launch/  config/  test/  and the Python tools
docker/                   Dockerfile, entrypoint, test runner
docker-compose.yml        test, benchmark, sim + noVNC
.github/workflows/ci.yml  colcon build and unit tests, then Docker and simulator tests
```

## Credits

The simulator is [f1tenth_gym](https://github.com/f1tenth/f1tenth_gym) and
[f1tenth_gym_ros](https://github.com/f1tenth/f1tenth_gym_ros) by the F1TENTH
team (MIT licence). They are fetched at a pinned commit when the image is
built and are not copied into this repository. The controller designs follow
the F1TENTH course labs.

This repository is MIT licensed, see [LICENSE](LICENSE).
