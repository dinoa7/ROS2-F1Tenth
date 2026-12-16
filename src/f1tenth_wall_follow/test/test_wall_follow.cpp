#include <cmath>
#include <limits>
#include <vector>

#include "f1tenth_wall_follow/wall_follow.hpp"
#include "gtest/gtest.h"

using f1tenth_wall_follow::DriveCommand;
using f1tenth_wall_follow::Pid;
using f1tenth_wall_follow::SpeedSchedule;
using f1tenth_wall_follow::WallEstimate;
using f1tenth_wall_follow::WallFollowConfig;
using f1tenth_wall_follow::WallFollower;
using f1tenth_wall_follow::closest_in_sector;
using f1tenth_wall_follow::estimate_wall;
using f1tenth_wall_follow::mean_in_sector;
using f1tenth_wall_follow::range_at_angle;
using f1tenth_wall_follow::speed_for_steering;

namespace
{
constexpr double kDeg = M_PI / 180.0;
constexpr double kFov = 270.0 * kDeg;
constexpr int kBeams = 1081;
constexpr double kAngleMin = -kFov / 2.0;
constexpr double kAngleInc = kFov / (kBeams - 1);

/// Scan of a car in a straight corridor.
/// `left` / `right` are perpendicular distances to each wall and `yaw` is the
/// car's heading relative to the corridor (+ = nose turned toward the left wall).
std::vector<float> corridor_scan(double left, double right, double yaw)
{
  std::vector<float> ranges(kBeams);
  for (int i = 0; i < kBeams; ++i) {
    const double beam = kAngleMin + i * kAngleInc + yaw;  // angle in the corridor frame
    const double s = std::sin(beam);
    double r = 30.0;
    if (s > 1e-6) {
      r = left / s;
    } else if (s < -1e-6) {
      r = right / -s;
    }
    ranges[i] = static_cast<float>(std::min(r, 30.0));
  }
  return ranges;
}
}  // namespace

TEST(RangeAtAngle, PicksTheBeamAtTheRequestedAngle)
{
  const auto scan = corridor_scan(1.0, 2.0, 0.0);
  EXPECT_NEAR(range_at_angle(scan, kAngleMin, kAngleInc, 90.0 * kDeg), 1.0, 1e-3);
  EXPECT_NEAR(range_at_angle(scan, kAngleMin, kAngleInc, -90.0 * kDeg), 2.0, 1e-3);
  EXPECT_NEAR(range_at_angle(scan, kAngleMin, kAngleInc, 30.0 * kDeg), 2.0, 1e-2);
}

TEST(RangeAtAngle, SkipsOverInvalidBeams)
{
  auto scan = corridor_scan(1.0, 2.0, 0.0);
  const int left_index = static_cast<int>(std::lround((90.0 * kDeg - kAngleMin) / kAngleInc));
  scan[left_index] = std::numeric_limits<float>::quiet_NaN();
  scan[left_index - 1] = std::numeric_limits<float>::infinity();
  EXPECT_NEAR(range_at_angle(scan, kAngleMin, kAngleInc, 90.0 * kDeg), 1.0, 1e-3);
}

TEST(RangeAtAngle, OutOfFieldOfViewIsNaN)
{
  const auto scan = corridor_scan(1.0, 2.0, 0.0);
  EXPECT_TRUE(std::isnan(range_at_angle(scan, kAngleMin, kAngleInc, 170.0 * kDeg)));
  EXPECT_TRUE(std::isnan(range_at_angle({}, kAngleMin, kAngleInc, 0.0)));
}

TEST(EstimateWall, ParallelCarHasZeroAlpha)
{
  const double theta = 45.0 * kDeg;
  const double b = 1.2;
  const double a = b / std::cos(theta);
  const WallEstimate wall = estimate_wall(a, b, theta, 1.0);
  EXPECT_NEAR(wall.alpha, 0.0, 1e-9);
  EXPECT_NEAR(wall.distance, 1.2, 1e-9);
  EXPECT_NEAR(wall.future_distance, 1.2, 1e-9);
}

TEST(EstimateWall, RecoversDistanceAndHeadingFromAnAngledScan)
{
  const double theta = 50.0 * kDeg;
  for (const double yaw_deg : {-20.0, -5.0, 10.0, 25.0}) {
    const double yaw = yaw_deg * kDeg;
    const auto scan = corridor_scan(0.8, 1.5, yaw);
    const double b = range_at_angle(scan, kAngleMin, kAngleInc, 90.0 * kDeg);
    const double a = range_at_angle(scan, kAngleMin, kAngleInc, 90.0 * kDeg - theta);
    const WallEstimate wall = estimate_wall(a, b, theta, 1.0);
    EXPECT_NEAR(wall.alpha, yaw, 5e-3) << "yaw " << yaw_deg;
    EXPECT_NEAR(wall.distance, 0.8, 5e-3) << "yaw " << yaw_deg;
    // Nosing toward the wall means it will be closer one metre on.
    EXPECT_NEAR(wall.future_distance, 0.8 - std::sin(yaw), 1e-2) << "yaw " << yaw_deg;
  }
}

TEST(Pid, ProportionalOnly)
{
  Pid pid(2.0, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(pid.update(0.5, 0.01), 1.0);
  EXPECT_DOUBLE_EQ(pid.update(-0.25, 0.01), -0.5);
}

TEST(Pid, DerivativeIsZeroOnFirstSampleThenTracksSlope)
{
  Pid pid(0.0, 0.0, 1.0);
  EXPECT_DOUBLE_EQ(pid.update(1.0, 0.1), 0.0);  // no derivative kick at start up
  EXPECT_NEAR(pid.update(1.5, 0.1), 5.0, 1e-9);
}

TEST(Pid, IntegralAccumulatesAndClamps)
{
  Pid pid(0.0, 1.0, 0.0, 0.3);
  EXPECT_NEAR(pid.update(1.0, 0.1), 0.1, 1e-9);
  EXPECT_NEAR(pid.update(1.0, 0.1), 0.2, 1e-9);
  for (int i = 0; i < 100; ++i) {
    pid.update(1.0, 0.1);
  }
  EXPECT_NEAR(pid.integral(), 0.3, 1e-9);  // anti windup
  pid.reset();
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}

TEST(Pid, ZeroDtDoesNotDivideByZero)
{
  Pid pid(1.0, 1.0, 1.0);
  pid.update(1.0, 0.0);
  EXPECT_TRUE(std::isfinite(pid.update(2.0, 0.0)));
}

TEST(Pid, FilteredDerivativeIgnoresASingleSampleSpike)
{
  const double dt = 0.004;  // a 250 Hz lidar
  Pid raw(0.0, 0.0, 1.0, 1.0, 0.0);
  Pid filtered(0.0, 0.0, 1.0, 1.0, 0.1);
  raw.update(0.0, dt);
  filtered.update(0.0, dt);
  // A 5 cm jump in one sample: 12.5 m/s unfiltered.
  EXPECT_NEAR(raw.update(0.05, dt), 12.5, 1e-9);
  EXPECT_LT(filtered.update(0.05, dt), 0.6);
}

TEST(Pid, FilteredDerivativeConvergesToASteadySlope)
{
  const double dt = 0.004;
  Pid pid(0.0, 0.0, 1.0, 1.0, 0.1);
  double output = 0.0;
  for (int i = 0; i < 500; ++i) {  // 2 s of error rising at 0.5 m/s
    output = pid.update(0.5 * i * dt, dt);
  }
  EXPECT_NEAR(output, 0.5, 0.01);
}

TEST(Sectors, ClosestAndMean)
{
  // 5 beams at -90, -45, 0, 45, 90 degrees.
  const std::vector<float> scan{1.0f, 2.0f, 9.0f, 4.0f, std::numeric_limits<float>::quiet_NaN()};
  const double amin = -90.0 * kDeg;
  const double ainc = 45.0 * kDeg;
  EXPECT_DOUBLE_EQ(closest_in_sector(scan, amin, ainc, -50.0 * kDeg, 50.0 * kDeg), 2.0);
  EXPECT_TRUE(std::isinf(closest_in_sector(scan, amin, ainc, 80.0 * kDeg, 100.0 * kDeg)));
  // Mean caps each beam (default 5 m): (2 + 5 + 4) / 3.
  EXPECT_NEAR(mean_in_sector(scan, amin, ainc, -50.0 * kDeg, 50.0 * kDeg), 11.0 / 3.0, 1e-9);
  EXPECT_DOUBLE_EQ(mean_in_sector(scan, amin, ainc, 80.0 * kDeg, 100.0 * kDeg), 0.0);
}

TEST(SpeedForSteering, SlowsDownAsTheTurnTightens)
{
  const SpeedSchedule schedule{3.0, 2.0, 1.0};
  EXPECT_DOUBLE_EQ(speed_for_steering(0.0, schedule), 3.0);
  EXPECT_DOUBLE_EQ(speed_for_steering(-9.0 * kDeg, schedule), 3.0);
  EXPECT_DOUBLE_EQ(speed_for_steering(15.0 * kDeg, schedule), 2.0);
  EXPECT_DOUBLE_EQ(speed_for_steering(-25.0 * kDeg, schedule), 1.0);
}

TEST(WallFollower, OnTargetAndParallelDrivesStraight)
{
  WallFollowConfig config;
  config.desired_distance = 1.0;
  WallFollower follower(config);
  const DriveCommand command =
    follower.update(corridor_scan(1.0, 1.0, 0.0), kAngleMin, kAngleInc, 0.02);
  ASSERT_TRUE(command.valid);
  EXPECT_NEAR(command.steering_angle, 0.0, 1e-2);
  EXPECT_DOUBLE_EQ(command.speed, config.speeds.straight_speed);
}

TEST(WallFollower, SteersTowardTheLeftWallWhenTooFar)
{
  WallFollowConfig config;
  config.desired_distance = 1.0;
  WallFollower follower(config);
  const DriveCommand command =
    follower.update(corridor_scan(1.6, 0.4, 0.0), kAngleMin, kAngleInc, 0.02);
  ASSERT_TRUE(command.valid);
  EXPECT_GT(command.error, 0.0);
  EXPECT_GT(command.steering_angle, 0.05);  // positive = left
}

TEST(WallFollower, SteersAwayFromTheLeftWallWhenTooClose)
{
  WallFollowConfig config;
  config.desired_distance = 1.0;
  WallFollower follower(config);
  const DriveCommand command =
    follower.update(corridor_scan(0.4, 1.6, 0.0), kAngleMin, kAngleInc, 0.02);
  ASSERT_TRUE(command.valid);
  EXPECT_LT(command.steering_angle, -0.05);
}

TEST(WallFollower, RightSideMirrorsTheLeft)
{
  WallFollowConfig config;
  config.desired_distance = 1.0;
  config.follow_left = false;
  WallFollower follower(config);
  // Too far from the right wall: steer right (negative).
  const DriveCommand command =
    follower.update(corridor_scan(0.4, 1.6, 0.0), kAngleMin, kAngleInc, 0.02);
  ASSERT_TRUE(command.valid);
  EXPECT_LT(command.steering_angle, -0.05);
}

TEST(WallFollower, SteeringIsClampedToTheServoLimit)
{
  WallFollowConfig config;
  config.kp = 100.0;
  WallFollower follower(config);
  const DriveCommand command =
    follower.update(corridor_scan(3.0, 0.3, 0.0), kAngleMin, kAngleInc, 0.02);
  ASSERT_TRUE(command.valid);
  EXPECT_DOUBLE_EQ(command.steering_angle, config.max_steering);
  EXPECT_DOUBLE_EQ(command.speed, config.speeds.sharp_speed);
}

TEST(WallFollower, ErrorIsClampedSoADoorwayDoesNotCauseADive)
{
  WallFollowConfig config;
  config.desired_distance = 1.0;
  config.max_error = 0.3;
  config.kp = 1.0;
  WallFollower follower(config);
  // The left wall is suddenly 4 m away, as when passing an open doorway.
  const DriveCommand command =
    follower.update(corridor_scan(4.0, 1.0, 0.0), kAngleMin, kAngleInc, 0.02);
  ASSERT_TRUE(command.valid);
  EXPECT_DOUBLE_EQ(command.error, 0.3);
  EXPECT_NEAR(command.steering_angle, 0.3, 1e-6);  // kp = 1, well short of full lock
}

/// Corridor scan with a wall across the corridor `ahead` metres in front.
std::vector<float> dead_end_scan(double left, double right, double ahead)
{
  auto scan = corridor_scan(left, right, 0.0);
  for (int i = 0; i < kBeams; ++i) {
    const double c = std::cos(kAngleMin + i * kAngleInc);
    if (c > 1e-6) {
      scan[i] = std::min(scan[i], static_cast<float>(ahead / c));
    }
  }
  return scan;
}

TEST(WallFollower, FrontGuardTurnsTowardTheOpenSide)
{
  WallFollowConfig config;
  config.front_clearance = 0.9;
  // Following the left wall into a corner with the wall 0.6 m ahead. The left
  // wall is close and the right is open: turn right, at full lock.
  WallFollower left_blocked(config);
  DriveCommand command =
    left_blocked.update(dead_end_scan(0.6, 4.0, 0.6), kAngleMin, kAngleInc, 0.02);
  ASSERT_TRUE(command.valid);
  EXPECT_TRUE(command.front_guard);
  EXPECT_DOUBLE_EQ(command.steering_angle, -config.max_steering);
  EXPECT_DOUBLE_EQ(command.speed, config.speeds.sharp_speed);

  // Mirror image: ran wide toward the outside wall, the open side is left.
  WallFollower right_blocked(config);
  command = right_blocked.update(dead_end_scan(4.0, 0.6, 0.6), kAngleMin, kAngleInc, 0.02);
  EXPECT_TRUE(command.front_guard);
  EXPECT_DOUBLE_EQ(command.steering_angle, config.max_steering);
}

TEST(WallFollower, FrontGuardStaysOutOfTheWayWhenTheRoadIsClear)
{
  WallFollowConfig config;
  WallFollower follower(config);
  const DriveCommand far =
    follower.update(dead_end_scan(0.9, 0.9, 3.0), kAngleMin, kAngleInc, 0.02);
  EXPECT_FALSE(far.front_guard);

  config.front_clearance = 0.0;  // disabled
  WallFollower no_guard(config);
  const DriveCommand close =
    no_guard.update(dead_end_scan(0.9, 0.9, 0.5), kAngleMin, kAngleInc, 0.02);
  EXPECT_FALSE(close.front_guard);
}

TEST(WallFollower, AllInvalidScanGivesNoCommand)
{
  WallFollower follower{WallFollowConfig{}};
  const std::vector<float> scan(kBeams, std::numeric_limits<float>::quiet_NaN());
  EXPECT_FALSE(follower.update(scan, kAngleMin, kAngleInc, 0.02).valid);
}

// Closed loop on a kinematic bicycle model: starting off-target and crooked,
// the controller has to settle onto the desired distance without hitting
// either wall.
TEST(WallFollower, ConvergesInAStraightCorridor)
{
  WallFollowConfig config;
  config.desired_distance = 0.9;
  WallFollower follower(config);

  const double corridor_width = 2.4;
  const double wheelbase = 0.33;
  const double dt = 0.02;
  double left = 1.6;           // start 0.7 m too far from the left wall
  double yaw = -10.0 * kDeg;   // and pointing away from it
  double min_clearance = std::numeric_limits<double>::infinity();

  for (int step = 0; step < 1000; ++step) {  // 20 simulated seconds
    const auto scan = corridor_scan(left, corridor_width - left, yaw);
    const DriveCommand command = follower.update(scan, kAngleMin, kAngleInc, dt);
    ASSERT_TRUE(command.valid);
    left -= command.speed * std::sin(yaw) * dt;
    yaw += command.speed / wheelbase * std::tan(command.steering_angle) * dt;
    min_clearance = std::min({min_clearance, left, corridor_width - left});
  }

  EXPECT_NEAR(left, config.desired_distance, 0.05);
  EXPECT_NEAR(yaw, 0.0, 2.0 * kDeg);
  EXPECT_GT(min_clearance, 0.3);
}
