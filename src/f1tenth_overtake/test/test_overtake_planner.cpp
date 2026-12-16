#include <cmath>
#include <sstream>
#include <vector>

#include "f1tenth_overtake/overtake_planner.hpp"
#include "gtest/gtest.h"

using f1tenth_overtake::Decision;
using f1tenth_overtake::Mode;
using f1tenth_overtake::OvertakeConfig;
using f1tenth_overtake::OvertakePlanner;
using f1tenth_overtake::TrackPoint;
using f1tenth_raceline::TrackerConfig;

namespace
{

const double kRadius = 30.0;
const std::size_t kCount = 1200;   // 0.157 m apart

// Counter-clockwise circle about the origin. Left of travel is the inside.
std::vector<TrackPoint> ring(double room = 1.2, double speed = 6.0)
{
  std::vector<TrackPoint> track;
  for (std::size_t i = 0; i < kCount; ++i) {
    const double angle = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(kCount);
    track.push_back({{kRadius * std::cos(angle), kRadius * std::sin(angle), speed}, room, room});
  }
  return track;
}

// A pose on the ring: `along` metres round from the +x axis, `left` metres
// towards the inside.
struct Pose {double x, y, yaw;};
Pose on_ring(double along, double left = 0.0)
{
  const double angle = along / kRadius;
  const double r = kRadius - left;
  return {r * std::cos(angle), r * std::sin(angle), angle + M_PI / 2.0};
}

Decision step(
  OvertakePlanner & planner, double ego_along, double ego_left, double ego_speed,
  double other_along, double other_left, double other_speed, double dt = 0.02)
{
  const Pose ego = on_ring(ego_along, ego_left);
  const Pose other = on_ring(other_along, other_left);
  return planner.update(ego.x, ego.y, ego.yaw, ego_speed, other.x, other.y, other_speed, dt);
}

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

TrackerConfig plain_tracker()
{
  TrackerConfig config;
  config.max_speed_lead = 0.0;   // the tests set the speed themselves
  return config;
}

}  // namespace

TEST(ParseTrack, ReadsFiveColumnsAndSkipsHeader)
{
  std::istringstream input("x,y,speed,room_left,room_right\n1,2,3,0.9,1.1\r\n4,5,6,0.8,1.2\n");
  const auto track = f1tenth_overtake::parse_track(input);
  ASSERT_EQ(track.size(), 2u);
  EXPECT_DOUBLE_EQ(track[0].point.speed, 3.0);
  EXPECT_DOUBLE_EQ(track[0].room_left, 0.9);
  EXPECT_DOUBLE_EQ(track[1].room_right, 1.2);
}

TEST(ParseTrack, RejectsALineWithoutWallRoom)
{
  std::istringstream input("x,y,speed\n1,2,3\n");
  EXPECT_THROW(f1tenth_overtake::parse_track(input), std::runtime_error);
}

TEST(LoadTrack, MissingFileThrows)
{
  EXPECT_THROW(f1tenth_overtake::load_track("/no/such/file.csv"), std::runtime_error);
}

TEST(Planner, GapIsSignedAndWrapsAcrossTheStartLine)
{
  OvertakePlanner planner(OvertakeConfig{}, plain_tracker(), ring());
  EXPECT_NEAR(planner.gap_between(0, 100), 100 * 0.157, 0.05);
  EXPECT_NEAR(planner.gap_between(100, 0), -100 * 0.157, 0.05);
  EXPECT_NEAR(planner.gap_between(kCount - 10, 10), 20 * 0.157, 0.05);   // other is ahead
  EXPECT_NEAR(planner.gap_between(10, kCount - 10), -20 * 0.157, 0.05);
}

TEST(Planner, PassingOffsetPicksTheSideWithMoreRoom)
{
  OvertakeConfig config;
  config.side_gap = 0.55;
  config.wall_margin = 0.30;
  OvertakePlanner planner(config, plain_tracker(), ring(1.2));
  double offset = 0.0;
  // Other car 0.2 m right of the line: more room on the left.
  ASSERT_TRUE(planner.passing_offset(0, -0.2, offset));
  EXPECT_NEAR(offset, -0.2 + 0.55, 1e-9);
  // Other car 0.2 m left of the line: pass on the right.
  ASSERT_TRUE(planner.passing_offset(0, 0.2, offset));
  EXPECT_NEAR(offset, 0.2 - 0.55, 1e-9);
}

TEST(Planner, PassingOffsetRefusesWhenTheCarDoesNotFitOnEitherSide)
{
  OvertakePlanner planner(OvertakeConfig{}, plain_tracker(), ring(0.7));
  double offset = 0.0;
  // 0.7 m of room, 0.45 m wall margin: the ego may go 0.25 m either way, needs 0.55.
  EXPECT_FALSE(planner.passing_offset(0, 0.0, offset));
}

TEST(Planner, WithNobodyCloseItJustRaces)
{
  OvertakePlanner planner(OvertakeConfig{}, plain_tracker(), ring());
  f1tenth_raceline::RacelineTracker plain(plain_tracker(), [] {
      std::vector<f1tenth_raceline::LinePoint> points;
      for (const auto & t : ring()) {points.push_back(t.point);}
      return points;
    } ());
  // Other car 40 m ahead: outside detect_distance.
  const Decision decision = step(planner, 0.0, 0.1, 5.0, 40.0, 0.0, 3.0);
  const Pose ego = on_ring(0.0, 0.1);
  const auto expected = plain.update(ego.x, ego.y, ego.yaw, 5.0);
  EXPECT_EQ(decision.mode, Mode::Racing);
  EXPECT_DOUBLE_EQ(decision.offset, 0.0);
  EXPECT_DOUBLE_EQ(decision.command.steering_angle, expected.steering_angle);
  EXPECT_DOUBLE_EQ(decision.command.speed, expected.speed);
}

TEST(Planner, IgnoresACarBehindAndACarThatIsNotOnTheTrack)
{
  OvertakePlanner planner(OvertakeConfig{}, plain_tracker(), ring());
  EXPECT_EQ(step(planner, 10.0, 0.0, 5.0, 5.0, 0.0, 3.0).mode, Mode::Racing);  // 5 m behind
  const Pose ego = on_ring(0.0);
  // "No opponent": a position far away from everything.
  EXPECT_EQ(planner.update(ego.x, ego.y, ego.yaw, 5.0, 1e9, 1e9, 0.0, 0.02).mode, Mode::Racing);
  // In the infield, level with a point 5 m ahead of the ego.
  const Pose infield = on_ring(5.0, 12.0);
  EXPECT_EQ(
    planner.update(ego.x, ego.y, ego.yaw, 5.0, infield.x, infield.y, 0.0, 0.02).mode,
    Mode::Racing);
}

TEST(Planner, StartsAPassTowardsTheRoomierSideAndRampsTheOffset)
{
  OvertakeConfig config;
  config.offset_rate = 1.0;
  OvertakePlanner planner(config, plain_tracker(), ring(1.2));
  // Other car 6 m ahead, 0.2 m right of the line.
  Decision decision = step(planner, 0.0, 0.0, 6.0, 6.0, -0.2, 3.0, 0.1);
  EXPECT_EQ(decision.mode, Mode::Passing);
  EXPECT_NEAR(decision.offset, 0.1, 1e-9);            // 1.0 m/s for 0.1 s, to the left
  decision = step(planner, 0.5, 0.0, 6.0, 6.3, -0.2, 3.0, 0.1);
  EXPECT_NEAR(decision.offset, 0.2, 1e-9);
  for (int i = 0; i < 10; ++i) {
    decision = step(planner, 0.5, 0.0, 6.0, 6.3, -0.2, 3.0, 0.1);
  }
  EXPECT_NEAR(decision.offset, -0.2 + config.side_gap, 1e-3);   // settles at the target
}

TEST(Planner, FollowsAtAGapWhenThereIsNoRoomToPass)
{
  OvertakeConfig config;
  config.follow_gap = 2.5;
  config.follow_gain = 1.0;
  OvertakePlanner planner(config, plain_tracker(), ring(0.7));
  // At the desired gap: match its speed.
  Decision decision = step(planner, 0.0, 0.0, 3.0, 2.5, 0.0, 3.0);
  EXPECT_EQ(decision.mode, Mode::Following);
  EXPECT_DOUBLE_EQ(decision.offset, 0.0);
  EXPECT_NEAR(decision.command.speed, 3.0, 0.1);
  // Too close: slower than the car ahead.
  EXPECT_LT(step(planner, 0.0, 0.0, 3.0, 1.5, 0.0, 3.0).command.speed, 2.2);
  // Further back: allowed to close up, but never faster than the racing line's speed.
  EXPECT_NEAR(step(planner, 0.0, 0.0, 3.0, 4.5, 0.0, 3.0).command.speed, 5.0, 0.1);
  EXPECT_DOUBLE_EQ(step(planner, 0.0, 0.0, 3.0, 10.0, 0.0, 3.0).command.speed, 6.0);
  // Right behind a stopped car: stop.
  EXPECT_DOUBLE_EQ(step(planner, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0).command.speed, 0.0);
}

TEST(Planner, DoesNotStartAPassOnASlowPartOfTheTrack)
{
  auto track = ring(1.2, 6.0);
  for (std::size_t i = 0; i < 200; ++i) {
    track[i].point.speed = 3.0;   // a corner: the first 31 m
  }
  OvertakePlanner planner(OvertakeConfig{}, plain_tracker(), track);
  EXPECT_EQ(step(planner, 5.0, 0.0, 3.0, 10.0, 0.0, 2.0).mode, Mode::Following);
  // Same situation on the fast part.
  OvertakePlanner on_straight(OvertakeConfig{}, plain_tracker(), track);
  EXPECT_EQ(step(on_straight, 60.0, 0.0, 6.0, 65.0, 0.0, 2.0).mode, Mode::Passing);
}

TEST(Planner, StraightAheadAndDistanceToPass)
{
  auto track = ring(1.2, 6.0);
  for (std::size_t i = 400; i < 500; ++i) {
    track[i].point.speed = 3.0;   // a corner starting 62.8 m round
  }
  OvertakeConfig config;
  config.clear_ahead = 3.0;
  config.min_closing_speed = 1.0;
  config.side_gap = 0.6;
  config.offset_rate = 0.6;       // so moving back takes 1 s
  OvertakePlanner planner(config, plain_tracker(), track);
  EXPECT_NEAR(planner.straight_ahead(0), 400 * 0.157, 0.2);
  EXPECT_NEAR(planner.straight_ahead(300), 100 * 0.157, 0.2);
  EXPECT_DOUBLE_EQ(planner.straight_ahead(450), 0.0);
  // 9 m behind + 3 m clear = 12 m to gain at 3 m/s closing = 4 s, plus 1 s to
  // move back, at 6 m/s = 30 m.
  EXPECT_NEAR(planner.distance_to_pass(9.0, 6.0, 3.0), 30.0, 1e-9);
  EXPECT_TRUE(std::isinf(planner.distance_to_pass(9.0, 6.0, 5.5)));   // barely slower
  EXPECT_TRUE(std::isinf(planner.distance_to_pass(9.0, 6.0, 7.0)));   // faster than us
}

TEST(Planner, OnlyStartsAPassItHasRoomToFinish)
{
  auto track = ring(1.2, 6.0);
  for (std::size_t i = 400; i < 500; ++i) {
    track[i].point.speed = 3.0;
  }
  // 9 m behind a car doing 3 m/s needs about 29.5 m, times the 1.2 safety factor: 35 m.
  OvertakePlanner early(OvertakeConfig{}, plain_tracker(), track);
  EXPECT_EQ(step(early, 20.0, 0.0, 6.0, 29.0, 0.0, 3.0).mode, Mode::Passing);    // 42 m left
  OvertakePlanner late(OvertakeConfig{}, plain_tracker(), track);
  EXPECT_EQ(step(late, 33.0, 0.0, 6.0, 42.0, 0.0, 3.0).mode, Mode::Following);   // 29 m left
  // A car that is only a little slower needs far more straight than there is.
  OvertakePlanner slow_closing(OvertakeConfig{}, plain_tracker(), track);
  EXPECT_EQ(step(slow_closing, 5.0, 0.0, 6.0, 14.0, 0.0, 4.8).mode, Mode::Following);
}

TEST(Planner, AbandonsAPassIfTheCornerArrivesBeforeItIsAlongside)
{
  auto track = ring(1.2, 6.0);
  for (std::size_t i = 400; i < 500; ++i) {
    track[i].point.speed = 3.0;
  }
  OvertakePlanner planner(OvertakeConfig{}, plain_tracker(), track);
  ASSERT_EQ(step(planner, 20.0, 0.0, 6.0, 29.0, 0.0, 3.0).mode, Mode::Passing);
  // The other car sped up: the ego reaches the corner still 5 m behind.
  EXPECT_EQ(step(planner, 63.5, 0.3, 6.0, 68.5, 0.0, 5.0).mode, Mode::Following);
}

TEST(Planner, AbandonsAPassIfTheRoomRunsOutBeforeItIsAlongside)
{
  auto track = ring(1.2);
  for (std::size_t i = 100; i < 400; ++i) {
    track[i].room_left = 0.6;
    track[i].room_right = 0.6;    // the track narrows from 15.7 m on
  }
  OvertakePlanner planner(OvertakeConfig{}, plain_tracker(), track);
  EXPECT_EQ(step(planner, 2.0, 0.0, 6.0, 10.0, 0.0, 3.0).mode, Mode::Passing);
  // The other car reaches the narrow part while the ego is still 6 m behind.
  EXPECT_EQ(step(planner, 10.0, 0.3, 6.0, 16.0, 0.0, 3.0).mode, Mode::Following);
}

TEST(Planner, KeepsGoingIfTheRoomRunsOutWhenAlreadyAlongside)
{
  auto track = ring(1.2);
  for (std::size_t i = 100; i < 400; ++i) {
    track[i].room_left = 0.6;
    track[i].room_right = 0.6;
  }
  OvertakePlanner planner(OvertakeConfig{}, plain_tracker(), track);
  EXPECT_EQ(step(planner, 2.0, 0.0, 6.0, 10.0, 0.0, 3.0).mode, Mode::Passing);
  // Only 1 m behind when the track narrows: braking now would be worse.
  const Decision decision = step(planner, 15.0, 0.5, 6.0, 16.0, 0.0, 3.0);
  EXPECT_EQ(decision.mode, Mode::Passing);
  // But the offset it asks for is pulled in to what the track allows there.
  for (int i = 0; i < 50; ++i) {
    step(planner, 16.0, 0.5, 6.0, 16.5, 0.0, 3.0);
  }
  EXPECT_LE(std::abs(step(planner, 16.0, 0.5, 6.0, 16.5, 0.0, 3.0).offset), 0.6 - 0.45 + 1e-9);
}

TEST(Planner, ReturnsToTheLineOnceTheOtherCarIsWellBehind)
{
  OvertakeConfig config;
  OvertakePlanner planner(config, plain_tracker(), ring(1.2));
  for (int i = 0; i < 100; ++i) {
    step(planner, 0.0, 0.0, 6.0, 6.0, -0.2, 3.0);
  }
  ASSERT_EQ(planner.mode(), Mode::Passing);
  // Just ahead: still passing, still offset.
  Decision decision = step(planner, 8.0, 0.35, 6.0, 6.5, -0.2, 3.0);
  EXPECT_EQ(decision.mode, Mode::Passing);
  EXPECT_GT(decision.offset, 0.3);
  // Clear ahead: back to racing, offset winds down to zero.
  decision = step(planner, 12.0, 0.35, 6.0, 7.0, -0.2, 3.0);
  EXPECT_EQ(decision.mode, Mode::Racing);
  for (int i = 0; i < 100; ++i) {
    decision = step(planner, 12.0, 0.0, 6.0, 7.0, -0.2, 3.0);
  }
  EXPECT_DOUBLE_EQ(decision.offset, 0.0);
}

TEST(Planner, ClosedLoopOvertakeOfASlowerCar)
{
  OvertakeConfig config;
  TrackerConfig tracker = plain_tracker();
  OvertakePlanner planner(config, tracker, ring(1.2, 6.0));
  const Pose start = on_ring(0.0);
  Bicycle ego{start.x, start.y, start.yaw};
  double other_along = 8.0;
  const double other_speed = 3.0;
  const double dt = 0.01;
  double closest = 1e9;
  double furthest_from_line = 0.0;
  bool passed = false;
  Decision decision;
  for (int i = 0; i < 2000; ++i) {     // 20 s
    const Pose other = on_ring(other_along, -0.1);
    decision = planner.update(
      ego.x, ego.y, ego.yaw, decision.command.speed, other.x, other.y, other_speed, dt);
    ego.step(decision.command.speed, decision.command.steering_angle, tracker.wheelbase, dt);
    other_along += other_speed * dt;
    closest = std::min(closest, std::hypot(ego.x - other.x, ego.y - other.y));
    furthest_from_line = std::max(furthest_from_line, std::abs(std::hypot(ego.x, ego.y) - kRadius));
    passed = passed || decision.gap < -config.clear_ahead;
  }
  EXPECT_TRUE(passed);
  EXPECT_GT(closest, 0.45);                    // car is 0.31 m wide
  EXPECT_LT(furthest_from_line, 1.2 - config.wall_margin + 0.1);
  EXPECT_EQ(decision.mode, Mode::Racing);
  EXPECT_NEAR(decision.offset, 0.0, 1e-6);
  EXPECT_LT(std::abs(std::hypot(ego.x, ego.y) - kRadius), 0.15);   // back on the line
}

TEST(Planner, ClosedLoopOnANarrowTrackItFollowsAndNeverHitsTheCarAhead)
{
  OvertakeConfig config;
  TrackerConfig tracker = plain_tracker();
  OvertakePlanner planner(config, tracker, ring(0.7, 6.0));
  const Pose start = on_ring(0.0);
  Bicycle ego{start.x, start.y, start.yaw};
  double other_along = 8.0;
  const double other_speed = 3.0;
  const double dt = 0.01;
  double speed = 0.0;
  double closest_gap = 1e9;
  Decision decision;
  for (int i = 0; i < 3000; ++i) {     // 30 s
    const Pose other = on_ring(other_along);
    decision = planner.update(ego.x, ego.y, ego.yaw, speed, other.x, other.y, other_speed, dt);
    // A car cannot change speed instantly: 6 m/s^2 either way.
    speed += std::clamp(decision.command.speed - speed, -6.0 * dt, 6.0 * dt);
    ego.step(speed, decision.command.steering_angle, tracker.wheelbase, dt);
    other_along += other_speed * dt;
    closest_gap = std::min(closest_gap, decision.gap);
  }
  EXPECT_EQ(decision.mode, Mode::Following);
  EXPECT_GT(closest_gap, 1.2);
  EXPECT_NEAR(decision.gap, config.follow_gap, 0.3);   // settled at the gap
  EXPECT_NEAR(speed, other_speed, 0.2);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
