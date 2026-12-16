#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "pure_pursuit_cpp/pure_pursuit_core.hpp"

using pure_pursuit_cpp::Command;
using pure_pursuit_cpp::Params;
using pure_pursuit_cpp::Point;
using pure_pursuit_cpp::PurePursuitCore;
using pure_pursuit_cpp::build_waypoints;
using pure_pursuit_cpp::load_csv;
using pure_pursuit_cpp::to_radians;

namespace
{
// Waypoints are stored (map y, map x). This helper takes ordinary (x, y).
Point xy(double x, double y) {return {y, x};}

// A 20 m x 10 m rectangle driven counter clockwise, starting along +x.
std::vector<Point> rectangle()
{
  return {xy(0, 0), xy(20, 0), xy(20, 10), xy(0, 10)};
}

// Quaternion z, w for a yaw angle.
struct Quat {double z, w;};
Quat yaw(double radians) {return {std::sin(radians / 2.0), std::cos(radians / 2.0)};}
}  // namespace

TEST(BuildWaypoints, DensityAndLoopClosure)
{
  const auto built = build_waypoints(rectangle(), 10);
  // Perimeter 60 m at 10 points per metre.
  EXPECT_EQ(built.size(), 600u);
  // The first segment generated is the closing one: last raw point -> first.
  EXPECT_DOUBLE_EQ(built.front()[0], 10.0);  // y of (0, 10)
  EXPECT_DOUBLE_EQ(built.front()[1], 0.0);
  // Consecutive points, including across the wrap, are 0.1 m apart.
  for (std::size_t i = 0; i < built.size(); ++i) {
    const Point & a = built[i];
    const Point & b = built[(i + 1) % built.size()];
    EXPECT_NEAR(std::hypot(a[0] - b[0], a[1] - b[1]), 0.1, 1e-9) << "at " << i;
  }
}

TEST(BuildWaypoints, SegmentCountRoundsUp)
{
  // 0.25 m apart at 10 per metre: ceil(2.5) = 3 points per segment, 2 segments.
  const auto built = build_waypoints({xy(0, 0), xy(0.25, 0)}, 10);
  EXPECT_EQ(built.size(), 6u);
}

TEST(BuildWaypoints, EmptyAndDuplicateInputs)
{
  EXPECT_TRUE(build_waypoints({}, 10).empty());
  // A zero length segment contributes nothing instead of dividing by zero.
  const auto built = build_waypoints({xy(0, 0), xy(0, 0), xy(1, 0)}, 10);
  EXPECT_EQ(built.size(), 20u);
}

TEST(LoadCsv, ReadsTwoColumnsAndSkipsBlankLines)
{
  const std::string path = testing::TempDir() + "/waypoints_test.csv";
  {
    std::ofstream file(path);
    file << "1.5,-2.25\n\n3e0,4\r\n";
  }
  const auto points = load_csv(path);
  ASSERT_EQ(points.size(), 2u);
  EXPECT_DOUBLE_EQ(points[0][0], 1.5);
  EXPECT_DOUBLE_EQ(points[0][1], -2.25);
  EXPECT_DOUBLE_EQ(points[1][0], 3.0);
  EXPECT_DOUBLE_EQ(points[1][1], 4.0);
  std::remove(path.c_str());
}

TEST(LoadCsv, MissingFileAndBadRowsThrowWithAReason)
{
  EXPECT_THROW(load_csv("/definitely/not/here.csv"), std::runtime_error);
  const std::string path = testing::TempDir() + "/waypoints_bad.csv";
  {
    std::ofstream file(path);
    file << "1.0,abc\n";
  }
  EXPECT_THROW(load_csv(path), std::runtime_error);
  std::remove(path.c_str());
}

TEST(PurePursuitCore, RejectsAnEmptyTrack)
{
  EXPECT_THROW(PurePursuitCore(Params{}, {}), std::invalid_argument);
}

TEST(PurePursuitCore, OnTheLineAndAlignedDrivesStraightAtMaxSpeed)
{
  Params params;
  params.min_speed = 1.0;
  params.max_speed = 3.0;
  PurePursuitCore core(params, rectangle());
  const Quat q = yaw(0.0);
  const Command command = core.update(5.0, 0.0, q.z, q.w);
  EXPECT_NEAR(command.steering_angle, 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(command.speed, 3.0);
}

TEST(PurePursuitCore, TargetWaypointIsAheadWithinTheLookAhead)
{
  Params params;
  params.min_look_ahead = 1.5;
  params.max_look_ahead = 1.5;
  PurePursuitCore core(params, rectangle());
  const Quat q = yaw(0.0);
  const Command command = core.update(5.0, 0.0, q.z, q.w);
  const Point & target = core.waypoints()[command.waypoint_index];
  EXPECT_NEAR(target[1], 6.5, 0.11);  // map x, about one look-ahead in front
  EXPECT_NEAR(target[0], 0.0, 1e-9);  // map y
}

TEST(PurePursuitCore, PathToTheLeftSteersLeft)
{
  PurePursuitCore core(Params{}, rectangle());
  const Quat q = yaw(0.0);
  // Car is 0.3 m to the right of the line (map y = -0.3), heading along it.
  const Command command = core.update(5.0, -0.3, q.z, q.w);
  EXPECT_GT(command.steering_angle, 0.01);  // ROS convention: positive = left
}

TEST(PurePursuitCore, PathToTheRightSteersRight)
{
  PurePursuitCore core(Params{}, rectangle());
  const Quat q = yaw(0.0);
  const Command command = core.update(5.0, 0.3, q.z, q.w);
  EXPECT_LT(command.steering_angle, -0.01);
}

TEST(PurePursuitCore, SteeringIsSymmetric)
{
  PurePursuitCore left(Params{}, rectangle());
  PurePursuitCore right(Params{}, rectangle());
  const Quat q = yaw(0.0);
  const Command a = left.update(5.0, -0.2, q.z, q.w);
  const Command b = right.update(5.0, 0.2, q.z, q.w);
  EXPECT_NEAR(a.steering_angle, -b.steering_angle, 1e-9);
}

TEST(PurePursuitCore, SteeringNeverExceedsTheConfiguredLimit)
{
  Params params;
  params.max_turn_deg = 20.0;
  PurePursuitCore core(params, rectangle());
  const Quat q = yaw(0.0);
  const Command command = core.update(5.0, -0.9, q.z, q.w);
  EXPECT_LE(std::abs(command.steering_angle), to_radians(20.0) + 1e-12);
}

TEST(PurePursuitCore, SpeedAndLookAheadDropAsSteeringSharpens)
{
  Params params;
  params.min_speed = 1.0;
  params.max_speed = 3.0;
  params.min_look_ahead = 1.0;
  params.max_look_ahead = 2.0;
  const Quat q = yaw(0.0);

  PurePursuitCore straight(params, rectangle());
  EXPECT_DOUBLE_EQ(straight.update(5.0, 0.0, q.z, q.w).speed, 3.0);
  EXPECT_DOUBLE_EQ(straight.look_ahead(), 2.0);

  PurePursuitCore sharp(params, rectangle());
  EXPECT_DOUBLE_EQ(sharp.update(5.0, -0.6, q.z, q.w).speed, 1.0);
  EXPECT_DOUBLE_EQ(sharp.look_ahead(), 1.0);

  // Somewhere between the two the middle tier has to appear.
  bool saw_middle = false;
  for (double offset = 0.0; offset < 0.6; offset += 0.005) {
    PurePursuitCore core(params, rectangle());
    if (core.update(5.0, -offset, q.z, q.w).speed == 2.0) {
      saw_middle = true;
      EXPECT_DOUBLE_EQ(core.look_ahead(), 1.5);
    }
  }
  EXPECT_TRUE(saw_middle);
}

TEST(PurePursuitCore, WaypointIndexWrapsAroundTheLoop)
{
  PurePursuitCore core(Params{}, rectangle());
  const std::size_t n = core.waypoints().size();
  // The interpolated list starts at raw corner (0, 10), so the index wraps
  // there. Drive along the top edge toward that corner (heading 180 degrees)
  // and on round it down the left edge.
  const Quat west = yaw(M_PI);
  std::size_t previous = core.update(3.0, 10.0, west.z, west.w).waypoint_index;
  EXPECT_GT(previous, n / 2);  // near the end of the list
  bool wrapped = false;
  for (double x = 2.9; x > 0.05; x -= 0.1) {
    const std::size_t index = core.update(x, 10.0, west.z, west.w).waypoint_index;
    wrapped = wrapped || index < previous;
    previous = index;
    ASSERT_LT(index, n);
  }
  const Quat south = yaw(-M_PI / 2.0);
  for (double y = 9.9; y > 7.0; y -= 0.1) {
    const std::size_t index = core.update(0.0, y, south.z, south.w).waypoint_index;
    wrapped = wrapped || index < previous;
    previous = index;
    ASSERT_LT(index, n);
  }
  EXPECT_LT(previous, n / 2);  // now near the start of the list
  EXPECT_TRUE(wrapped);
}

TEST(PurePursuitCore, SittingExactlyOnTheTargetDoesNotProduceNaN)
{
  // One waypoint, car on top of it: the Python would divide by zero here.
  PurePursuitCore core(Params{}, {xy(0, 0), xy(0.05, 0)});
  const Quat q = yaw(0.0);
  const Command command = core.update(0.0, 0.0, q.z, q.w);
  EXPECT_TRUE(std::isfinite(command.steering_angle));
  EXPECT_TRUE(std::isfinite(command.speed));
}

// Closed loop on a kinematic bicycle: the controller has to get the car
// round the whole rectangle and keep it near the line.
TEST(PurePursuitCore, TracksAClosedLoopOnABicycleModel)
{
  Params params;
  params.min_speed = 1.5;
  params.max_speed = 3.0;
  params.min_look_ahead = 1.0;
  params.max_look_ahead = 1.5;
  PurePursuitCore core(params, rectangle());

  const double wheelbase = 0.33;
  const double dt = 0.02;
  double x = 2.0, y = 0.4, heading = 0.2;  // start off the line and crooked
  double distance = 0.0;
  double worst_error = 0.0;
  bool visited_far_side = false;

  for (int step = 0; step < 4000 && distance < 62.0; ++step) {
    const Quat q = yaw(heading);
    const Command command = core.update(x, y, q.z, q.w);
    x += command.speed * std::cos(heading) * dt;
    y += command.speed * std::sin(heading) * dt;
    heading += command.speed / wheelbase * std::tan(command.steering_angle) * dt;
    distance += command.speed * dt;

    // Distance to the nearest edge of the rectangle, once settled.
    if (distance > 5.0) {
      const double dx = std::max({0.0 - x, 0.0, x - 20.0});
      const double dy = std::max({0.0 - y, 0.0, y - 10.0});
      const double outside = std::hypot(dx, dy);
      const double inside = std::min({x, 20.0 - x, y, 10.0 - y});
      const double error = outside > 0.0 ? outside : std::max(inside, 0.0);
      worst_error = std::max(worst_error, error);
    }
    if (y > 9.0) {
      visited_far_side = true;
    }
  }

  EXPECT_GE(distance, 62.0) << "the car stopped making progress";
  EXPECT_TRUE(visited_far_side);
  // Corners are cut by roughly a look-ahead; anything worse means it lost the line.
  EXPECT_LT(worst_error, 1.0);
  // Back on the first edge after a full lap.
  EXPECT_NEAR(y, 0.0, 0.3);
}
