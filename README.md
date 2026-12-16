# F1TENTH Autonomous Racing Stack (ROS 2)

[![CI](https://github.com/dinoa7/ROS2-F1Tenth/actions/workflows/ci.yml/badge.svg)](https://github.com/dinoa7/ROS2-F1Tenth/actions/workflows/ci.yml)

A ROS 2 Humble workspace for a 1/10 scale autonomous race car: automatic
emergency braking, wall following, follow-the-gap and pure pursuit, written in
C++ with unit tests, plus a Docker simulator setup in which every controller is
tested by actually driving laps. On top of that sits a racing line optimiser
that turns a map into a minimum-curvature line with a speed profile, and laps
the simulated Spielberg circuit 2.5 s faster than driving down the middle, a
driver trained with reinforcement learning (PPO) that races from lidar alone
(and a second one that is also told its position on the map), and a head-to-head mode that catches a second car, waits behind it through the
corners and overtakes it on a straight.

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
| `f1tenth_raceline` | Racing line optimiser and the node that drives the line | Python, C++ | New in 2026 |
| `f1tenth_rl` | PPO drivers (lidar only, and lidar with map position): training environment, trained policies, ROS node | Python | New in 2026 |
| `f1tenth_overtake` | Head-to-head planner: follow a slower car, pass it on a straight | C++ | New in 2026 |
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
| `controller` | `gap_follow`, `wall_follow`, `pure_pursuit`, `pure_pursuit_cpp`, `raceline`, `ppo`, `ppo_map`, `overtake`, `none` | `gap_follow` |
| `sim` | `none` (real car), `headless`, `gui` | `none` |
| `aeb` | `true` puts emergency braking between the controller and `/drive` | `false` |
| `aeb_latch` | `true` holds the brake until `/aeb_node/reset` is called | `true` |
| `params_file` | controller parameters | `f1tenth_bringup/config/controllers.yaml` |
| `waypoints_path` | pure pursuit waypoints | Levine loop |
| `raceline_path` | `controller:=raceline` only: CSV of x, y, speed, room left, room right | Spielberg racing line |
| `weights_path` | `controller:=ppo` or `ppo_map`: trained policy file | Spielberg policy |
| `centerline_path` | `controller:=ppo_map` only: centerline the policy was trained on | Spielberg centerline |
| `opponent` | `none`, `centerline`, `raceline`: adds a second car to the headless simulator, driving that line | `none` |
| `opponent_speed_scale` | fraction of its line's speed profile the second car drives at | `0.5` |
| `sx1`, `sy1`, `stheta1` | start pose of the second car | `2.0`, `0.5`, `0.0` |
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
(`ttc.hpp`, `wall_follow.hpp`, `gap_follow.hpp`, `pure_pursuit_core.hpp`,
`raceline_tracker.hpp`). The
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

## Racing line (`f1tenth_raceline`)

<img src="spielberg_raceline.png" alt="Centerline and racing line on the Spielberg circuit" width="640">

Grey is the centerline. The coloured line is the racing line, red where the
car is slow and green where it is flat out.

The controllers above follow walls, gaps or a recorded path. None of them
decides where on the track the car should be. This package does, in three
steps, all from the map alone:

1. **Centerline.** Compute every free cell's distance to the nearest wall and
   walk along the ridge of that field from the start pose until the loop
   closes. This gives the middle of the track and the room on each side.
2. **Minimum-curvature line.** Let every point slide sideways within the
   track, keeping a margin from the walls (0.6 m by default: half the car plus
   room for tracking error), and choose the offsets that minimise curvature.
   Curvature is what limits cornering speed, so a straighter line is a faster
   one. Linearised, this is a bounded least-squares problem, solved in two
   stages that are explained at the top of
   [`optimize.py`](src/f1tenth_raceline/f1tenth_raceline/optimize.py).
3. **Speed profile.** For each point, the fastest speed that respects a
   cornering limit (6 m/s² sideways), then a backward pass for braking
   (6 m/s²) and a forward pass for traction (5 m/s²), capped at 8 m/s.

The same follower (`raceline_follower_node`, C++) then drives either line. It
is pure pursuit with a speed-dependent look-ahead, plus a correction for
understeer and a rule that slows the car down if it is ever well off the line.

Result on the Spielberg circuit, same follower, same vehicle limits:

| | Centerline | Racing line |
|---|---|---|
| Length | 341.7 m | 340.5 m |
| Tightest corner radius | 0.91 m | 2.06 m |
| Slowest corner | 2.3 m/s | 3.5 m/s |
| Predicted lap | 47.2 s | 45.3 s |
| **Lap driven in the simulator** (flying lap) | **48.9 s** | **46.4 s** |
| Closest the car's body came to a wall | 0.55 m | 0.21 m |

The car is about a second slower than predicted on both lines because the
simulated speed controller lags the profile, which the prediction ignores. The
gap between the two lines is what the prediction said it would be.

To build a line for another map:

```bash
ros2 run f1tenth_raceline generate_raceline \
    --map /sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map.yaml \
    --start 0.0 0.0 0.276 --output-dir ./lines --plot ./lines/lines.png
ros2 launch f1tenth_bringup race_launch.py controller:=raceline sim:=headless \
    raceline_path:=$(pwd)/lines/raceline.csv \
    map_path:=/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map stheta:=0.276
```

This is a geometric optimiser: it minimises curvature, which is close to but
not the same as minimising lap time, and the speed profile is a point-mass
model with fixed acceleration limits.

## Learned driver (`f1tenth_rl`)

Everything above is hand-written control. This package is the other approach:
a small neural network that learned to drive by trial and error in the
simulator, using PPO from [Stable-Baselines3](https://github.com/DLR-RM/stable-baselines3).

| | |
|---|---|
| What it sees | 108 lidar distances (the closest reading in each slice of the scan), its speed, and its own last command. No map and no position. |
| What it controls | Steering angle and target speed (1 to 8 m/s), 50 times a second |
| Reward | Metres gained along the track each step, a penalty for touching a wall, a small charge for jerky steering |
| Network | Two hidden layers of 128 units |
| Training | 3 million decisions on Spielberg (16 hours of simulated driving), 8 simulators in parallel, random start points. 32 minutes on 4 CPU cores, no GPU |

Training needs PyTorch. Driving does not: the trained weights are exported to
a 250 kB file and the ROS node runs the network with NumPy, so the normal
Docker image stays small. A test checks that the NumPy version gives the same
outputs PyTorch did.

### Benchmark on Spielberg

All three drive the same simulated car with the same 8 m/s speed cap, through
ROS in real time.

| Driver | Needs | Flying lap | Closest to a wall |
|---|---|---|---|
| Follow the gap | Lidar | 75.6 s | not recorded |
| Racing line follower | Map and position | 46.4 s | 0.21 m |
| **PPO** | **Lidar** | **42.2 s** | **0.16 m** |

The learned driver is the fastest of the three. Part of that is fair and part
is not: the racing line's speed profile is deliberately limited to 6 m/s² of
cornering, while the policy found out for itself how much grip the simulator
really has (about 10 m/s²) and uses it. Raising the racing line's limits would
close some of the gap.

Run faster than real time in the bare simulator, from 20 start points spread
round the track and two laps each, the policy finished 20 of 20 runs without
touching a wall, with flying laps between 42.4 and 42.5 s.

### What it did not learn

It learned Spielberg, not driving in general. On Vegas, a track from the
simulator that it never saw, it crashed in 8 of 8 attempts. Two experiments
on the way are worth recording:

- A policy stopped after only 200,000 decisions was slower on Spielberg
  (45.6 s) but did complete Vegas, 8 clean laps out of 8. More training made
  it faster and more specialised.
- Training on two tracks at once (Spielberg and Berlin, `--track` twice) gave
  42.3 s on Spielberg and no crashes on Vegas, but that policy got stuck
  partway round Vegas and crashed in 6 of 20 runs on Berlin. It is not shipped.

### With map position (`controller:=ppo_map`)

A second policy gets everything the first one does, plus where it is on the
track: how far it is to the side of the centerline, how far its heading is
from the track's, and which way the track turns at ten distances from 2 m to
30 m ahead. Same network, same reward, same training budget.

| Driver | Flying lap, bare simulator | Flying lap through ROS | Clean runs from 40 starts |
|---|---|---|---|
| PPO, lidar only | 42.45 s | 42.2 s | 39 |
| PPO, lidar and map position | 42.21 s | 42.1 s | 39 |

Knowing the track ahead bought about a quarter of a second a lap. That is a
small gain, and the honest reading is that the lidar-only policy had already
learned the circuit from what it could see, so on a track it had memorised
there was little left for the map to add.

Things to know about it:

- **The shipped file is the checkpoint from 1.0 million decisions, not the end
  of the run.** Training was not stable. The policy collapsed and recovered
  more than once, and the final one at 3 million crashed from every start. The
  checkpoints at 1.0 and 2.0 million were both clean, and the earlier one was
  slightly faster. `train_ppo` writes a drivable checkpoint every 500,000
  decisions for this reason.
- **One start in 40 fails for both policies**, the same one: a standing start
  at one point on the track from which the car is in a wall within about 3 m.
  The 20 start grid used above does not include that point. Why that pose is
  bad has not been tracked down.
- **It cuts closer to the walls.** Through ROS its body came within 0.08 m of
  a wall, against 0.16 m for the lidar-only policy. Clean in the simulator,
  too close for a real car.
- **It needs a pose in the map frame.** In the simulator that comes for free.
  On a real car it is the particle filter's output, with its noise and delay.
  The lidar-only driver does not have that dependency.
- Like the first policy, it knows Spielberg only.

```bash
ros2 launch f1tenth_bringup race_launch.py controller:=ppo_map sim:=headless \
    map_path:=/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map stheta:=0.276

# retrain it (in the train image)
ros2 run f1tenth_rl train_ppo --observation map --output /rl_output/ppo_spielberg_map.npz
```

### Scoring and retraining

```bash
# score the shipped policy: 20 starts, 2 laps each
ros2 run f1tenth_rl evaluate_ppo \
    --weights $(ros2 pkg prefix f1tenth_rl)/share/f1tenth_rl/config/ppo_spielberg.npz --brief

# the same on Vegas, which it never trained on
ros2 run f1tenth_rl evaluate_ppo --weights ... --starts 8 --laps 1 --brief \
    --map /opt/f1tenth_gym/gym/f110_gym/envs/maps/vegas --start 12.87 -7.45 0.0

# retrain from scratch (builds a larger image with PyTorch)
docker compose run --rm train
```

## Head-to-head overtaking (`f1tenth_overtake`)

Two cars on Spielberg. The second car drives a line at a fraction of its speed
profile; the first runs the racing line and has to get past without touching
it or a wall.

```bash
ros2 launch f1tenth_bringup race_launch.py sim:=headless controller:=overtake \
    opponent:=raceline opponent_speed_scale:=0.5 \
    map_path:=/sim_ws/src/f1tenth_gym_ros/maps/Spielberg_map \
    sx:=0.1674 sy:=-0.6413 stheta:=0.2607 sx1:=11.6 sy1:=3.2 stheta1:=0.27
ros2 topic echo /overtake_node/mode     # racing, following or passing
```

The planner sits on top of the racing line follower and only changes two
things: how fast the car may go, and how far to the side of the line it
drives. It has three modes.

- **Racing.** No car within 15 m ahead. Drive the racing line as usual.
- **Following.** Hold a 2.5 m gap by matching the other car's speed. This is
  where it spends every corner.
- **Passing.** Move to the side with more room and go by at racing speed, then
  come back to the line once 3 m clear.

The decision to pass is the part that matters. The racing line file now also
stores how much room there is to the left and right of every point, so the
planner knows which side has space for a car's width plus margins. Before
committing it works out how many metres the pass will take at the current
closing speed, including moving over and moving back, and compares that with
the length of straight left in front of it (with a 20 percent reserve). If the
straight is too short it stays behind and waits for the next one. If a corner
arrives before it has drawn alongside, it drops back.

| Opponent | Result | Closest the two bodies came | Closest to a wall |
|---|---|---|---|
| Racing line at 50 % speed | Passed cleanly | 0.23 m | 0.24 m |
| Centerline at 50 % speed | Passed cleanly | 0.22 m | 0.17 m |
| Racing line at 70 % speed | Followed for about 20 s, then passed cleanly | 0.24 m | 0.29 m |
| Racing line at 50 % speed, **planner off** | Ran into the back of it | contact | |

The last row is the control: the plain racing line follower in the same
scenario drives into the slower car, so the test would notice if the planner
stopped doing anything. Contact is judged by the test from both cars' body
outlines, not by the planner.

Limits, stated plainly:

- **The other car's position comes straight from the simulator**
  (`/opp_racecar/odom`). There is no detector. On real cars that position
  would have to come from lidar clustering or from the other car sharing its
  pose, and it would be noisier than this.
- **The opponent does not defend.** It holds its line at a steady fraction of
  its speed profile. A car that weaves or brakes unexpectedly is not tested.
- **One opponent, one circuit.** Spielberg only, like the racing line.
- The margins are small. 0.17 m from a wall is a clean pass in a simulator and
  an optimistic one on a real floor.

## Test results

`docker compose run --rm test` runs all of this. Lap times are from one run on
a 4 core cloud VM and vary by a few tenths of a second between runs.

| Check | What it proves | Result |
|---|---|---|
| `f1tenth_aeb` gtest | TTC maths, debounce, latch, hysteresis | 12 tests pass |
| `f1tenth_wall_follow` gtest | Geometry, PID, guards, convergence on a bicycle model | 23 tests pass |
| `f1tenth_gap_follow` gtest | Each pipeline stage, symmetry, edge cases | 25 tests pass |
| `pure_pursuit_cpp` gtest | Waypoint building, steering, full loop on a bicycle model | 16 tests pass |
| `f1tenth_raceline` gtest | Line follower: target choice, steering, speed rules, full loop on a bicycle model | 24 tests pass |
| `f1tenth_raceline` pytest | Centerline, optimiser and speed profile on drawn tracks with known answers; the shipped lines against the map | 29 tests pass |
| Parity test | C++ port and Python node agree on 12,000 poses over 2 tracks and 3 tunings | Largest steering difference 1.1e-16 rad |
| Wall follow in the simulator | Clean lap of the Levine hallway (60 m) | 45.6 s |
| Follow the gap in the simulator | Clean lap of the Spielberg circuit (333 m) | 75.6 s, top speed 5 m/s |
| Pure pursuit (Python) in the simulator | Clean lap of Levine | 22.6 s |
| Pure pursuit (C++) in the simulator | Clean lap of Levine | 22.6 s |
| AEB, stuck throttle at a wall at 3 m/s | Car stops and the latched brake holds | Stops 0.5 m short |
| Same run without AEB | The scenario really is a crash | Hits the wall, as expected |
| Pure pursuit lap with AEB in the loop | No false triggers | Clean lap |
| Centerline vs racing line in the simulator | Two clean laps of Spielberg on each, racing line must be faster | 48.9 s vs 46.4 s |
| `f1tenth_rl` pytest | Observation, lap counting, the NumPy network against PyTorch's outputs, and map position inputs, and both shipped policies driving 8 starts of 2 laps in the bare simulator | 21 tests pass |
| PPO drivers in the simulator through ROS | Two clean laps of Spielberg each, lidar only and with map position | 42.2 s and 42.1 s |
| `f1tenth_overtake` gtest | Gap and side choice, pass or wait decision, mode changes, speed and offset limits | 19 tests pass |
| Overtaking in the simulator, three opponents | Starts behind, ends ahead, no contact with the car or a wall | Closest pass 0.22 m |
| Same scenario without the planner | The scenario really is a collision | Contact, as expected |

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

## Versions it works with

The setup every result here was produced with is written into the repository,
so a rebuild next year starts from the same pieces:

| What | Version | Where it is fixed |
|---|---|---|
| ROS 2 | Humble, base image `ros:humble` by digest | `docker/Dockerfile`, `.github/workflows/ci.yml` |
| Simulator | f1tenth_gym `4fdb9c7`, f1tenth_gym_ros `883394d` | `docker/Dockerfile` |
| Python packages for driving and tests | NumPy 1.22.0, SciPy 1.11.4, Numba 0.68.1, gym 0.19.0 and the rest | `docker/requirements.lock` |
| Python packages for retraining | Stable-Baselines3 2.4.1, PyTorch 2.14.1, Gymnasium 1.0.0 and the rest | `docker/requirements-train.lock` |

System packages installed with `apt` (the ROS message packages, RViz, pytest)
are not fixed to exact versions. They follow the ROS Humble package repository.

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
- **The racing line is only as good as the follower's tracking.** The line
  itself stays 0.6 m from every wall, but at speed the car drifts up to about
  0.3 m off it, and its body comes within 0.21 m of a wall at one corner of
  Spielberg. A line built with a smaller margin (0.4 m) was faster on paper
  and clipped a wall in the simulator, which is why the default is 0.6 m. The
  understeer correction is derived from the simulator's tyre model and would
  have to be measured again on a real car.
- **The PPO drivers only work on Spielberg.** See
  [What it did not learn](#what-it-did-not-learn). It is also the least
  explainable controller here: it passes its tests, but nothing proves it
  will not crash from a state the tests did not visit.
- **Overtaking uses the simulator's knowledge of where the other car is**, and
  the other car never defends. See
  [Head-to-head overtaking](#head-to-head-overtaking-f1tenth_overtake).
- **Retraining is not run in CI.** CI tests the shipped policy. The `train`
  image is not built there (it downloads PyTorch), and a retrained policy will
  not be bit-identical: the seed is fixed, but thread timing still varies.
- **The racing line is generated and tested on one circuit**, Spielberg. The
  optimiser's unit tests use two small drawn tracks, but no other real map.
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
  f1tenth_raceline/       f1tenth_raceline/ (Python optimiser)  include/ + src/ (C++ follower)
                          config/ (Spielberg lines)  test/ (gtest + pytest)
  f1tenth_rl/             f1tenth_rl/ (environment, training, NumPy policy, ROS node)
                          config/ (trained policy)  test/ (pytest)
  f1tenth_overtake/       include/ (planner)  src/ (node)  test/ (gtest)
  f1tenth_bringup/        launch/  config/  test/  and the Python tools
docker/                   Dockerfile, entrypoint, test runner
docker-compose.yml        test, benchmark, train, sim + noVNC
.github/workflows/ci.yml  colcon build and unit tests, then Docker and simulator tests
```

## Credits

The simulator is [f1tenth_gym](https://github.com/f1tenth/f1tenth_gym) and
[f1tenth_gym_ros](https://github.com/f1tenth/f1tenth_gym_ros) by the F1TENTH
team (MIT licence). They are fetched at a pinned commit when the image is
built and are not copied into this repository. The controller designs follow
the F1TENTH course labs.

This repository is MIT licensed, see [LICENSE](LICENSE).
