// Offline replay of the pure pursuit controller, with no ROS graph.
//
//   pure_pursuit_replay WAYPOINTS.csv POSES.csv MIN_SPEED MAX_SPEED
//       MIN_LOOK_AHEAD MAX_LOOK_AHEAD WP_PER_METER MAX_TURN_DEG [--bench REPEATS]
//
// POSES.csv has one pose per line: x,y,qz,qw (the fields the node reads from
// Odometry). Without --bench it prints "steering,speed,waypoint_index" per
// pose, at full double precision, for the parity test against the Python
// node. With --bench it instead replays the file REPEATS times and prints
// per-pose timings in nanoseconds, one per line, for the latency benchmark.
// Each timed step also fills in the AckermannDriveStamped message, because
// the Python callback being compared against does that too.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "pure_pursuit_cpp/pure_pursuit_core.hpp"

namespace
{
struct Pose
{
  double x, y, qz, qw;
};

std::vector<Pose> load_poses(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open pose file '" + path + "'");
  }
  std::vector<Pose> poses;
  std::string line;
  while (std::getline(file, line)) {
    if (line.find_first_not_of(" \t\r\n") == std::string::npos) {
      continue;
    }
    Pose pose{};
    if (std::sscanf(line.c_str(), "%lf,%lf,%lf,%lf", &pose.x, &pose.y, &pose.qz, &pose.qw) != 4) {
      throw std::runtime_error("bad pose line: '" + line + "'");
    }
    poses.push_back(pose);
  }
  return poses;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 9 && argc != 11) {
    std::fprintf(
      stderr,
      "usage: %s WAYPOINTS.csv POSES.csv MIN_SPEED MAX_SPEED MIN_LOOK_AHEAD MAX_LOOK_AHEAD "
      "WP_PER_METER MAX_TURN_DEG [--bench REPEATS]\n", argv[0]);
    return 2;
  }
  try {
    pure_pursuit_cpp::Params params;
    params.min_speed = std::stod(argv[3]);
    params.max_speed = std::stod(argv[4]);
    params.min_look_ahead = std::stod(argv[5]);
    params.max_look_ahead = std::stod(argv[6]);
    params.wp_per_meter = std::stoi(argv[7]);
    params.max_turn_deg = std::stod(argv[8]);
    const auto raw = pure_pursuit_cpp::load_csv(argv[1]);
    const auto poses = load_poses(argv[2]);

    if (argc == 9) {
      pure_pursuit_cpp::PurePursuitCore core(params, raw);
      for (const Pose & pose : poses) {
        const auto command = core.update(pose.x, pose.y, pose.qz, pose.qw);
        std::printf(
          "%.17g,%.17g,%zu\n", command.steering_angle, command.speed, command.waypoint_index);
      }
      return 0;
    }

    if (std::strcmp(argv[9], "--bench") != 0) {
      std::fprintf(stderr, "unknown option %s\n", argv[9]);
      return 2;
    }
    const int repeats = std::stoi(argv[10]);
    double checksum = 0.0;  // keeps the optimiser from deleting the work
    for (int r = 0; r < repeats; ++r) {
      pure_pursuit_cpp::PurePursuitCore core(params, raw);
      for (const Pose & pose : poses) {
        const auto start = std::chrono::steady_clock::now();
        const auto command = core.update(pose.x, pose.y, pose.qz, pose.qw);
        ackermann_msgs::msg::AckermannDriveStamped drive;
        drive.drive.speed = static_cast<float>(command.speed);
        drive.drive.steering_angle = static_cast<float>(command.steering_angle);
        const auto stop = std::chrono::steady_clock::now();
        checksum += drive.drive.steering_angle + drive.drive.speed;
        std::printf(
          "%lld\n", static_cast<long long>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(stop - start).count()));
      }
    }
    std::fprintf(stderr, "checksum %.6f\n", checksum);
    return 0;
  } catch (const std::exception & error) {
    std::fprintf(stderr, "error: %s\n", error.what());
    return 1;
  }
}
