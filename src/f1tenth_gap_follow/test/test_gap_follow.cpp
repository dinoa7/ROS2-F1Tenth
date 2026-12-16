#include <cmath>
#include <limits>
#include <vector>

#include "f1tenth_gap_follow/gap_follow.hpp"
#include "gtest/gtest.h"

using f1tenth_gap_follow::DriveCommand;
using f1tenth_gap_follow::Gap;
using f1tenth_gap_follow::GapFollowConfig;
using f1tenth_gap_follow::ProcessedScan;
using f1tenth_gap_follow::apply_safety_bubble;
using f1tenth_gap_follow::extend_disparities;
using f1tenth_gap_follow::find_best_point;
using f1tenth_gap_follow::find_max_gap;
using f1tenth_gap_follow::follow_the_gap;
using f1tenth_gap_follow::preprocess;
using f1tenth_gap_follow::side_distance;
using f1tenth_gap_follow::speed_for;

namespace
{
constexpr double kDeg = M_PI / 180.0;
constexpr double kFov = 270.0 * kDeg;
constexpr int kBeams = 1081;
constexpr double kAngleMin = -kFov / 2.0;
constexpr double kAngleInc = kFov / (kBeams - 1);

int index_of(double angle_deg)
{
  return static_cast<int>(std::lround((angle_deg * kDeg - kAngleMin) / kAngleInc));
}

/// A scan reading `base` everywhere.
std::vector<float> flat_scan(float base)
{
  return std::vector<float>(kBeams, base);
}

/// Set the beams between two angles (degrees, inclusive) to `value`.
void paint(std::vector<float> & scan, double from_deg, double to_deg, float value)
{
  for (int i = index_of(from_deg); i <= index_of(to_deg); ++i) {
    scan[i] = value;
  }
}
}  // namespace

TEST(Preprocess, CropsToTheForwardFieldOfView)
{
  GapFollowConfig config;
  config.fov = 180.0 * kDeg;
  const ProcessedScan scan = preprocess(flat_scan(2.0f), kAngleMin, kAngleInc, config);
  EXPECT_NEAR(scan.angle_min, -90.0 * kDeg, kAngleInc);
  EXPECT_NEAR(scan.angle_of(scan.ranges.size() - 1), 90.0 * kDeg, kAngleInc);
  EXPECT_EQ(scan.ranges.size(), 721u);  // 180 degrees at 0.25 degrees per beam, inclusive
}

TEST(Preprocess, InvalidReturnsBecomeMaxRangeAndFarOnesAreClipped)
{
  GapFollowConfig config;
  config.max_range = 4.0;
  config.smoothing_window = 1;
  auto raw = flat_scan(2.0f);
  raw[index_of(0.0)] = std::numeric_limits<float>::quiet_NaN();
  raw[index_of(10.0)] = std::numeric_limits<float>::infinity();
  raw[index_of(20.0)] = 25.0f;
  raw[index_of(30.0)] = 0.0f;
  const ProcessedScan scan = preprocess(raw, kAngleMin, kAngleInc, config);
  const auto at = [&](double deg) {
      return scan.ranges[std::lround((deg * kDeg - scan.angle_min) / scan.angle_increment)];
    };
  EXPECT_DOUBLE_EQ(at(0.0), 4.0);
  EXPECT_DOUBLE_EQ(at(10.0), 4.0);
  EXPECT_DOUBLE_EQ(at(20.0), 4.0);
  EXPECT_DOUBLE_EQ(at(30.0), 4.0);
  EXPECT_DOUBLE_EQ(at(-45.0), 2.0);
}

TEST(Preprocess, MovingAverageSmoothsASpike)
{
  GapFollowConfig config;
  config.smoothing_window = 5;
  auto raw = flat_scan(1.0f);
  raw[index_of(0.0)] = 6.0f;
  const ProcessedScan scan = preprocess(raw, kAngleMin, kAngleInc, config);
  const std::size_t center = scan.ranges.size() / 2;
  EXPECT_NEAR(scan.ranges[center], 2.0, 1e-6);       // (4 * 1 + 6) / 5
  EXPECT_NEAR(scan.ranges[center + 2], 2.0, 1e-6);   // still inside the window
  EXPECT_NEAR(scan.ranges[center + 3], 1.0, 1e-6);   // outside it
}

TEST(Preprocess, EmptyScanGivesEmptyResult)
{
  EXPECT_TRUE(preprocess({}, kAngleMin, kAngleInc, GapFollowConfig{}).ranges.empty());
}

TEST(SafetyBubble, ZeroesBeamsAroundTheClosestPoint)
{
  GapFollowConfig config;
  config.bubble_radius = 0.5;
  ProcessedScan scan;
  scan.angle_min = -90.0 * kDeg;
  scan.angle_increment = 1.0 * kDeg;
  scan.ranges.assign(181, 3.0);
  scan.ranges[90] = 1.0;  // obstacle dead ahead at 1 m

  const std::size_t closest = apply_safety_bubble(scan, config);
  EXPECT_EQ(closest, 90u);
  // asin(0.5 / 1.0) = 30 degrees each side, rounded up to the next beam
  EXPECT_DOUBLE_EQ(scan.ranges[90], 0.0);
  EXPECT_DOUBLE_EQ(scan.ranges[60], 0.0);
  EXPECT_DOUBLE_EQ(scan.ranges[120], 0.0);
  EXPECT_DOUBLE_EQ(scan.ranges[58], 3.0);
  EXPECT_DOUBLE_EQ(scan.ranges[122], 3.0);
}

TEST(SafetyBubble, ObstacleInsideTheBubbleBlanksItsSideAndLeavesAWayOut)
{
  GapFollowConfig config;
  config.bubble_radius = 0.5;
  ProcessedScan scan;
  scan.angle_min = -90.0 * kDeg;
  scan.angle_increment = 1.0 * kDeg;
  scan.ranges.assign(181, 3.0);
  scan.ranges[10] = 0.2;  // 80 degrees to the right, closer than the bubble
  apply_safety_bubble(scan, config);
  // Saturates at 90 degrees either side of the obstacle.
  for (int i = 0; i <= 100; ++i) {
    EXPECT_DOUBLE_EQ(scan.ranges[i], 0.0) << i;
  }
  for (int i = 101; i <= 180; ++i) {
    EXPECT_DOUBLE_EQ(scan.ranges[i], 3.0) << i;
  }
}

TEST(MaxGap, FindsTheLongestFreeRun)
{
  //                            0  1  2  3  4  5  6  7  8  9
  const std::vector<double> r{2, 2, 0, 3, 3, 3, 3, 0, 2, 2};
  const Gap gap = find_max_gap(r, 1.0);
  EXPECT_EQ(gap.start, 3u);
  EXPECT_EQ(gap.end, 7u);
  EXPECT_EQ(gap.size(), 4u);
}

TEST(MaxGap, TieGoesToTheDeeperGap)
{
  const std::vector<double> r{2, 2, 2, 0, 5, 5, 5};
  const Gap gap = find_max_gap(r, 1.0);
  EXPECT_EQ(gap.start, 4u);
}

TEST(MaxGap, NothingFreeIsAnEmptyGap)
{
  EXPECT_TRUE(find_max_gap({0.5, 0.2, 0.9}, 1.0).empty());
  EXPECT_TRUE(find_max_gap({}, 1.0).empty());
}

TEST(BestPoint, AimsAtTheMiddleOfTheDeepestPlateau)
{
  //                            0  1  2  3  4  5  6  7  8
  const std::vector<double> r{2, 2, 6, 6, 6, 6, 6, 2, 2};
  const Gap gap{0, 9};
  EXPECT_EQ(find_best_point(r, gap, 0.9), 4u);
}

TEST(BestPoint, IgnoresAShorterPlateauOfTheSameDepth)
{
  //                            0  1  2  3  4  5  6  7  8  9
  const std::vector<double> r{6, 2, 2, 6, 6, 6, 6, 6, 2, 2};
  const Gap gap{0, 10};
  EXPECT_EQ(find_best_point(r, gap, 0.9), 5u);
}

TEST(Disparity, WidensAnObstacleEdgeByHalfTheCarWidth)
{
  GapFollowConfig config;
  config.car_half_width = 0.25;
  config.disparity_threshold = 0.5;
  ProcessedScan scan;
  scan.angle_min = -90.0 * kDeg;
  scan.angle_increment = 1.0 * kDeg;
  scan.ranges.assign(181, 5.0);
  for (int i = 0; i <= 80; ++i) {
    scan.ranges[i] = 1.0;  // wall on the right, edge between index 80 and 81
  }
  extend_disparities(scan, config);
  // atan(0.25 / 1.0) = 14.04 degrees, so 15 beams past the edge get the near range
  EXPECT_DOUBLE_EQ(scan.ranges[81], 1.0);
  EXPECT_DOUBLE_EQ(scan.ranges[95], 1.0);
  EXPECT_DOUBLE_EQ(scan.ranges[96], 5.0);
  EXPECT_DOUBLE_EQ(scan.ranges[80], 1.0);  // near side untouched
}

TEST(Disparity, NeverMakesABeamLonger)
{
  GapFollowConfig config;
  ProcessedScan scan;
  scan.angle_increment = 1.0 * kDeg;
  scan.ranges = {5.0, 5.0, 1.0, 0.4, 0.4, 5.0, 5.0, 2.0, 5.0};
  const auto before = scan.ranges;
  extend_disparities(scan, config);
  for (std::size_t i = 0; i < before.size(); ++i) {
    EXPECT_LE(scan.ranges[i], before[i]);
  }
}

TEST(Speed, FastOnAnOpenStraightSlowWhenTurningOrBlocked)
{
  GapFollowConfig config;
  config.min_speed = 1.0;
  config.max_speed = 4.0;
  config.slow_distance = 1.0;
  config.fast_distance = 5.0;
  EXPECT_DOUBLE_EQ(speed_for(0.0, 6.0, config), 4.0);
  EXPECT_DOUBLE_EQ(speed_for(0.0, 0.5, config), 1.0);
  EXPECT_DOUBLE_EQ(speed_for(config.max_steering, 6.0, config), 1.0);
  EXPECT_NEAR(speed_for(0.0, 3.0, config), 2.5, 1e-9);
  // Monotonic in both inputs.
  EXPECT_GT(speed_for(0.1, 4.0, config), speed_for(0.3, 4.0, config));
  EXPECT_GT(speed_for(0.1, 4.0, config), speed_for(0.1, 2.0, config));
}

TEST(FollowTheGap, OpenRoadDrivesStraightAtFullSpeed)
{
  GapFollowConfig config;
  const DriveCommand command = follow_the_gap(flat_scan(10.0f), kAngleMin, kAngleInc, config);
  ASSERT_TRUE(command.valid);
  EXPECT_FALSE(command.blocked);
  // Every beam ties for "closest", so the bubble lands on one edge and nudges
  // the centre of the gap a little. Near enough straight, near enough flat out.
  EXPECT_NEAR(command.steering_angle, 0.0, 4.0 * kDeg);
  EXPECT_GT(command.speed, 0.9 * config.max_speed);
}

TEST(FollowTheGap, ObstacleOnTheRightSteersLeft)
{
  auto scan = flat_scan(6.0f);
  paint(scan, -90.0, 10.0, 1.0f);
  const DriveCommand command = follow_the_gap(scan, kAngleMin, kAngleInc, GapFollowConfig{});
  ASSERT_TRUE(command.valid);
  EXPECT_GT(command.steering_angle, 10.0 * kDeg);
}

TEST(FollowTheGap, ObstacleOnTheLeftSteersRight)
{
  auto scan = flat_scan(6.0f);
  paint(scan, -10.0, 90.0, 1.0f);
  const DriveCommand command = follow_the_gap(scan, kAngleMin, kAngleInc, GapFollowConfig{});
  ASSERT_TRUE(command.valid);
  EXPECT_LT(command.steering_angle, -10.0 * kDeg);
}

TEST(FollowTheGap, MirroredScanGivesMirroredSteering)
{
  auto scan = flat_scan(1.5f);
  paint(scan, 20.0, 45.0, 6.0f);
  std::vector<float> mirrored(scan.rbegin(), scan.rend());
  const GapFollowConfig config;
  const DriveCommand a = follow_the_gap(scan, kAngleMin, kAngleInc, config);
  const DriveCommand b = follow_the_gap(mirrored, kAngleMin, kAngleInc, config);
  EXPECT_NEAR(a.steering_angle, -b.steering_angle, 1.0 * kDeg);
  EXPECT_NEAR(a.speed, b.speed, 1e-6);
}

TEST(FollowTheGap, AimsThroughADoorwayAndNotAtItsEdge)
{
  // Wall 1.5 m ahead with an opening from 15 to 45 degrees on the left.
  auto scan = flat_scan(1.5f);
  paint(scan, 15.0, 45.0, 6.0f);
  const DriveCommand command = follow_the_gap(scan, kAngleMin, kAngleInc, GapFollowConfig{});
  ASSERT_TRUE(command.valid);
  // Disparity extension eats into both sides, the target stays inside.
  EXPECT_GT(command.target_angle, 20.0 * kDeg);
  EXPECT_LT(command.target_angle, 40.0 * kDeg);
  EXPECT_NEAR(command.target_range, 6.0, 0.5);
}

TEST(SideDistance, ReadsTheClosestReturnBesideTheCar)
{
  auto scan = flat_scan(5.0f);
  paint(scan, 80.0, 100.0, 0.4f);     // left side
  paint(scan, -130.0, -120.0, 0.7f);  // right rear quarter
  paint(scan, -30.0, 30.0, 0.1f);     // dead ahead: not a side
  EXPECT_NEAR(side_distance(scan, kAngleMin, kAngleInc, true), 0.4, 1e-6);
  EXPECT_NEAR(side_distance(scan, kAngleMin, kAngleInc, false), 0.7, 1e-6);
}

TEST(SideDistance, NarrowScanHasNoSideInformation)
{
  // A 90 degree scan never reaches the side sector.
  const std::vector<float> scan(91, 1.0f);
  EXPECT_TRUE(std::isinf(side_distance(scan, -45.0 * kDeg, 1.0 * kDeg, true)));
}

TEST(FollowTheGap, SideGuardCancelsATurnIntoAWallBesideTheCar)
{
  // Mid left-hand corner: the way out is ahead-left, but the inside wall is
  // 0.25 m from the left flank.
  auto scan = flat_scan(1.5f);
  paint(scan, 20.0, 50.0, 6.0f);
  auto guarded = scan;
  paint(guarded, 95.0, 125.0, 0.25f);

  const GapFollowConfig config;
  const DriveCommand open = follow_the_gap(scan, kAngleMin, kAngleInc, config);
  EXPECT_GT(open.steering_angle, 10.0 * kDeg);
  EXPECT_FALSE(open.side_guard);

  const DriveCommand blocked = follow_the_gap(guarded, kAngleMin, kAngleInc, config);
  EXPECT_DOUBLE_EQ(blocked.steering_angle, 0.0);
  EXPECT_TRUE(blocked.side_guard);

  // The same wall on the other side does not stop a left turn.
  auto other_side = scan;
  paint(other_side, -125.0, -95.0, 0.25f);
  EXPECT_GT(follow_the_gap(other_side, kAngleMin, kAngleInc, config).steering_angle, 10.0 * kDeg);
}

TEST(FollowTheGap, SteeringIsClamped)
{
  auto scan = flat_scan(1.0f);
  paint(scan, 70.0, 90.0, 6.0f);
  const GapFollowConfig config;
  const DriveCommand command = follow_the_gap(scan, kAngleMin, kAngleInc, config);
  EXPECT_DOUBLE_EQ(command.steering_angle, config.max_steering);
}

TEST(FollowTheGap, BoxedInStops)
{
  const DriveCommand command =
    follow_the_gap(flat_scan(0.1f), kAngleMin, kAngleInc, GapFollowConfig{});
  ASSERT_TRUE(command.valid);
  EXPECT_TRUE(command.blocked);
  EXPECT_DOUBLE_EQ(command.speed, 0.0);
}

TEST(FollowTheGap, EmptyOrAllNaNScanDoesNotCrash)
{
  const GapFollowConfig config;
  EXPECT_FALSE(follow_the_gap({}, kAngleMin, kAngleInc, config).valid);
  const std::vector<float> nans(kBeams, std::numeric_limits<float>::quiet_NaN());
  const DriveCommand command = follow_the_gap(nans, kAngleMin, kAngleInc, config);
  EXPECT_TRUE(command.valid);  // all "no return" reads as open space
  EXPECT_TRUE(std::isfinite(command.steering_angle));
}
