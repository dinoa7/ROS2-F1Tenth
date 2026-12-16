#include <cmath>
#include <sstream>
#include <vector>

#include "f1tenth_raceline/raceline_tracker.hpp"
#include "gtest/gtest.h"

using f1tenth_raceline::Command;
using f1tenth_raceline::LinePoint;
using f1tenth_raceline::RacelineTracker;
using f1tenth_raceline::TrackerConfig;

namespace
{

// Counter-clockwise circle about the origin.
std::vector<LinePoint> circle(double radius, std::size_t count, double speed = 3.0)
{
  std::vector<LinePoint> points;
  for (std::size_t i = 0; i < count; ++i) {
    const double angle = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(count);
    points.push_back({radius * std::cos(angle), radius * std::sin(angle), speed});
  }
  return points;
}

// Kinematic bicycle, the model pure pursuit is derived from.
struct Bicycle
{
  double x, y, yaw;
  void step(double speed, double steering, double wheelbase, double dt)
  {
    x += speed * std::cos(yaw) * dt;
    y += speed * std::sin(yaw) * dt;
    yaw += speed * std::tan(steering) / wheelbase * dt;
  }
};

}  // namespace

TEST(ParseLine, ReadsRowsAndSkipsHeader)
{
  std::istringstream input("x,y,speed\n1.0,2.0,3.0\r\n\n4,5,6\n");
  const auto points = f1tenth_raceline::parse_line(input);
  ASSERT_EQ(points.size(), 2u);
  EXPECT_DOUBLE_EQ(points[0].x, 1.0);
  EXPECT_DOUBLE_EQ(points[0].speed, 3.0);
  EXPECT_DOUBLE_EQ(points[1].y, 5.0);
}

TEST(ParseLine, RejectsShortRows)
{
  std::istringstream input("1.0,2.0,3.0\n4.0,5.0\n");
  EXPECT_THROW(f1tenth_raceline::parse_line(input), std::runtime_error);
}

TEST(ParseLine, RejectsGarbageAfterData)
{
  std::istringstream input("1.0,2.0,3.0\nfoo,bar,baz\n");
  EXPECT_THROW(f1tenth_raceline::parse_line(input), std::runtime_error);
}

TEST(LoadLine, MissingFileThrows)
{
  EXPECT_THROW(f1tenth_raceline::load_line("/no/such/line.csv"), std::runtime_error);
}

TEST(Yaw, FromQuaternion)
{
  EXPECT_NEAR(f1tenth_raceline::yaw_from_quaternion(0, 0, 0, 1), 0.0, 1e-12);
  const double half = M_PI / 4.0;  // 90 degrees about z
  EXPECT_NEAR(
    f1tenth_raceline::yaw_from_quaternion(0, 0, std::sin(half), std::cos(half)),
    M_PI / 2.0, 1e-12);
  EXPECT_NEAR(
    f1tenth_raceline::yaw_from_quaternion(0, 0, std::sin(-half), std::cos(-half)),
    -M_PI / 2.0, 1e-12);
}

TEST(Tracker, NeedsThreePoints)
{
  EXPECT_THROW(RacelineTracker(TrackerConfig{}, {{0, 0, 1}, {1, 0, 1}}), std::invalid_argument);
}

TEST(Tracker, FindsNearestPointAndCrossTrackError)
{
  RacelineTracker tracker(TrackerConfig{}, circle(10.0, 360));
  // 0.5 m outside the circle at 90 degrees.
  const Command command = tracker.update(0.0, 10.5, M_PI, 2.0);
  EXPECT_EQ(command.nearest_index, 90u);
  EXPECT_NEAR(command.cross_track_error, 0.5, 1e-6);
}

TEST(Tracker, SteersLeftOnALeftHandCircleAndRightWhenReversed)
{
  RacelineTracker left(TrackerConfig{}, circle(5.0, 360));
  EXPECT_GT(left.update(5.0, 0.0, M_PI / 2.0, 2.0).steering_angle, 0.0);

  auto reversed = circle(5.0, 360);
  std::reverse(reversed.begin(), reversed.end());
  RacelineTracker right(TrackerConfig{}, reversed);
  EXPECT_LT(right.update(5.0, 0.0, -M_PI / 2.0, 2.0).steering_angle, 0.0);
}

TEST(Tracker, OnACircleTheSteeringMatchesTheCircleRadius)
{
  // A car exactly on a circle of radius R needs steering atan(wheelbase / R).
  const double radius = 6.0;
  TrackerConfig config;
  RacelineTracker tracker(config, circle(radius, 720));
  const Command command = tracker.update(radius, 0.0, M_PI / 2.0, 3.0);
  EXPECT_NEAR(command.steering_angle, std::atan(config.wheelbase / radius), 0.005);
}

TEST(Tracker, UndersteerGradientAddsSteeringInProportionToLateralAcceleration)
{
  const double radius = 6.0;
  TrackerConfig plain;
  TrackerConfig compensated;
  compensated.understeer_gradient = 0.003;
  RacelineTracker a(plain, circle(radius, 720));
  RacelineTracker b(compensated, circle(radius, 720));
  const double speed = 6.0;  // lateral acceleration v^2 / R = 6 m/s^2
  const double base = a.update(radius, 0.0, M_PI / 2.0, speed).steering_angle;
  const double more = b.update(radius, 0.0, M_PI / 2.0, speed).steering_angle;
  EXPECT_NEAR(more - base, 0.003 * 6.0, 0.002);
  // Standing still there is nothing to compensate.
  RacelineTracker c(compensated, circle(radius, 720));
  RacelineTracker d(plain, circle(radius, 720));
  EXPECT_DOUBLE_EQ(
    c.update(radius, 0.0, M_PI / 2.0, 0.0).steering_angle,
    d.update(radius, 0.0, M_PI / 2.0, 0.0).steering_angle);
}

TEST(Tracker, SteeringIsClamped)
{
  TrackerConfig config;
  RacelineTracker tracker(config, circle(10.0, 360));
  // Facing the wrong way: the target is far to the side.
  const Command command = tracker.update(10.0, 0.0, -M_PI / 2.0, 0.0);
  EXPECT_LE(std::abs(command.steering_angle), config.max_steering + 1e-12);
}

TEST(Tracker, LookaheadGrowsWithSpeedBetweenItsLimits)
{
  TrackerConfig config;
  RacelineTracker tracker(config, circle(20.0, 720));
  const double slow = tracker.update(20.0, 0.0, M_PI / 2.0, 0.0).lookahead;
  const double mid = tracker.update(20.0, 0.0, M_PI / 2.0, 3.0).lookahead;
  const double fast = tracker.update(20.0, 0.0, M_PI / 2.0, 100.0).lookahead;
  EXPECT_DOUBLE_EQ(slow, config.min_lookahead);
  EXPECT_NEAR(mid, config.min_lookahead + config.lookahead_gain * 3.0, 1e-12);
  EXPECT_DOUBLE_EQ(fast, config.max_lookahead);
}

TEST(Tracker, TargetIsAtLeastOneLookaheadAway)
{
  TrackerConfig config;
  const auto line = circle(10.0, 360);
  RacelineTracker tracker(config, line);
  const Command command = tracker.update(10.0, 0.0, M_PI / 2.0, 4.0);
  const auto & target = line[command.target_index];
  EXPECT_GE(std::hypot(target.x - 10.0, target.y), command.lookahead);
  EXPECT_GT(command.target_index, command.nearest_index);
}

TEST(Tracker, SpeedComesFromTheProfileAndIsScaled)
{
  TrackerConfig config;
  config.speed_scale = 0.5;
  RacelineTracker tracker(config, circle(10.0, 360, 4.0));
  EXPECT_DOUBLE_EQ(tracker.update(10.0, 0.0, M_PI / 2.0, 2.0).speed, 2.0);
}

TEST(Tracker, SpeedCommandLeadsTheMeasuredSpeedByALimitedAmount)
{
  TrackerConfig config;
  config.max_speed_lead = 1.5;
  RacelineTracker tracker(config, circle(10.0, 360, 8.0));
  EXPECT_DOUBLE_EQ(tracker.update(10.0, 0.0, M_PI / 2.0, 0.0).speed, 1.5);   // launch
  EXPECT_DOUBLE_EQ(tracker.update(10.0, 0.0, M_PI / 2.0, 4.0).speed, 5.5);
  EXPECT_DOUBLE_EQ(tracker.update(10.0, 0.0, M_PI / 2.0, 7.5).speed, 8.0);   // profile wins
  // Braking is never limited: going too fast, the command is the profile.
  EXPECT_DOUBLE_EQ(tracker.update(10.0, 0.0, M_PI / 2.0, 12.0).speed, 8.0);

  config.max_speed_lead = 0.0;  // off
  RacelineTracker uncapped(config, circle(10.0, 360, 8.0));
  EXPECT_DOUBLE_EQ(uncapped.update(10.0, 0.0, M_PI / 2.0, 0.0).speed, 8.0);
}

TEST(Tracker, SlowsDownToRejoinWhenFarFromTheLine)
{
  TrackerConfig config;
  config.max_speed_lead = 0.0;
  config.rejoin_distance = 0.35;
  config.rejoin_speed = 2.0;
  RacelineTracker tracker(config, circle(10.0, 360, 6.0));
  EXPECT_DOUBLE_EQ(tracker.update(10.2, 0.0, M_PI / 2.0, 5.0).speed, 6.0);  // 0.2 m off: fine
  EXPECT_DOUBLE_EQ(tracker.update(10.6, 0.0, M_PI / 2.0, 5.0).speed, 2.0);  // 0.6 m off
}

TEST(Tracker, SpeedNeverDropsBelowTheMinimum)
{
  TrackerConfig config;
  RacelineTracker tracker(config, circle(10.0, 360, 0.0));
  EXPECT_DOUBLE_EQ(tracker.update(10.0, 0.0, M_PI / 2.0, 0.0).speed, config.min_speed);
}

TEST(Tracker, BrakesEarlyForASlowSectionAhead)
{
  auto line = circle(10.0, 360, 6.0);
  // Arc length per point is 10 * 2 pi / 360 = 0.1745 m. Slow zone 3 points ahead.
  line[3].speed = 2.0;
  TrackerConfig config;
  config.speed_preview = 0.15;
  config.max_speed_lead = 0.0;
  RacelineTracker tracker(config, line);
  // At 6 m/s the preview reaches 0.9 m ahead, past the slow point.
  EXPECT_DOUBLE_EQ(tracker.update(10.0, 0.0, M_PI / 2.0, 6.0).speed, 2.0);
  // Standing still there is no preview, so the local speed applies.
  RacelineTracker standing(config, line);
  EXPECT_DOUBLE_EQ(standing.update(10.0, 0.0, M_PI / 2.0, 0.0).speed, 6.0);
}

TEST(Tracker, WindowedSearchIgnoresACloserPartOfTheLineFurtherRound)
{
  // A hairpin: out along y = 0, back along y = 0.4. The return leg passes
  // within 0.4 m of the outward leg.
  std::vector<LinePoint> line;
  for (int i = 0; i <= 200; ++i) {
    line.push_back({0.1 * i, 0.0, 2.0});
  }
  for (int i = 200; i >= 0; --i) {
    line.push_back({0.1 * i, 0.4, 2.0});
  }
  TrackerConfig config;
  config.search_window = 30;
  RacelineTracker tracker(config, line);
  EXPECT_EQ(tracker.update(5.0, 0.0, 0.0, 2.0).nearest_index, 50u);
  // Drifted towards the return leg, which is now the closer one.
  const Command command = tracker.update(5.1, 0.25, 0.0, 2.0);
  EXPECT_EQ(command.nearest_index, 51u);
}

TEST(Tracker, RelocalizesWhenTheCarIsFarFromTheWindow)
{
  RacelineTracker tracker(TrackerConfig{}, circle(10.0, 360));
  EXPECT_EQ(tracker.update(10.0, 0.0, M_PI / 2.0, 1.0).nearest_index, 0u);
  // Teleport to the other side of the circle.
  EXPECT_EQ(tracker.update(-10.0, 0.0, -M_PI / 2.0, 1.0).nearest_index, 180u);
}

TEST(Tracker, WrapsAroundTheEndOfTheLine)
{
  const auto line = circle(10.0, 360);
  RacelineTracker tracker(TrackerConfig{}, line);
  const double angle = 2.0 * M_PI * 358.0 / 360.0;
  const Command command = tracker.update(
    10.0 * std::cos(angle), 10.0 * std::sin(angle), angle + M_PI / 2.0, 2.0);
  EXPECT_EQ(command.nearest_index, 358u);
  EXPECT_LT(command.target_index, 20u);  // wrapped past the start
  EXPECT_GT(command.steering_angle, 0.0);
}

TEST(Tracker, ReportsSignedLateralPositionAndArcLength)
{
  RacelineTracker tracker(TrackerConfig{}, circle(10.0, 360));
  // Counter-clockwise: left of travel is towards the centre.
  EXPECT_NEAR(tracker.update(9.6, 0.0, M_PI / 2.0, 2.0).lateral, 0.4, 1e-3);
  EXPECT_NEAR(tracker.update(10.3, 0.0, M_PI / 2.0, 2.0).lateral, -0.3, 1e-3);
  EXPECT_NEAR(tracker.length(), 2.0 * M_PI * 10.0, 0.01);
  EXPECT_NEAR(tracker.arc_length(90), 0.25 * tracker.length(), 0.01);
  EXPECT_EQ(tracker.nearest_index(0.0, 12.0), 90u);
  EXPECT_NEAR(tracker.lateral_offset(90, 0.0, 12.0), -2.0, 1e-3);
}

TEST(Tracker, WithAnOffsetItDrivesAParallelLine)
{
  const double radius = 8.0;
  TrackerConfig config;
  RacelineTracker tracker(config, circle(radius, 720, 3.0));
  Bicycle car{radius, 0.0, M_PI / 2.0};
  const double offset = 0.6;  // left = inside of this circle
  double worst_late_error = 0.0;
  for (int step = 0; step < 4000; ++step) {
    const Command command = tracker.update(car.x, car.y, car.yaw, 3.0, offset);
    car.step(3.0, command.steering_angle, config.wheelbase, 0.01);
    if (step > 2000) {
      worst_late_error = std::max(
        worst_late_error, std::abs(std::hypot(car.x, car.y) - (radius - offset)));
      // On the offset line the tracker reports a small error, so no rejoin slow-down.
      EXPECT_LT(command.cross_track_error, 0.2);
    }
  }
  EXPECT_LT(worst_late_error, 0.15);
}

TEST(Tracker, ClosedLoopConvergesOntoACircleFromAnOffset)
{
  const double radius = 8.0;
  TrackerConfig config;
  RacelineTracker tracker(config, circle(radius, 720, 3.0));
  Bicycle car{radius + 0.8, 0.0, M_PI / 2.0 + 0.3};
  const double dt = 0.01;
  double worst_late_error = 0.0;
  for (int step = 0; step < 4000; ++step) {
    const Command command = tracker.update(car.x, car.y, car.yaw, 3.0);
    car.step(3.0, command.steering_angle, config.wheelbase, dt);
    if (step > 2000) {
      worst_late_error = std::max(worst_late_error, std::abs(std::hypot(car.x, car.y) - radius));
    }
  }
  // Pure pursuit on a circle settles slightly inside it (chord vs arc).
  EXPECT_LT(worst_late_error, 0.15);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
