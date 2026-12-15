#include <cmath>
#include <limits>
#include <vector>

#include "f1tenth_aeb/ttc.hpp"
#include "gtest/gtest.h"

using f1tenth_aeb::BrakeDecision;
using f1tenth_aeb::min_time_to_collision;

namespace
{
const double kInf = std::numeric_limits<double>::infinity();
const float kNaN = std::numeric_limits<float>::quiet_NaN();

// 5 beams from -90 to +90 degrees, index 2 points straight ahead.
const double kAngleMin = -M_PI / 2.0;
const double kAngleInc = M_PI / 4.0;
}  // namespace

TEST(MinTimeToCollision, HeadOnWallIsRangeOverSpeed)
{
  const std::vector<float> ranges{10.0f, 10.0f, 4.0f, 10.0f, 10.0f};
  EXPECT_NEAR(min_time_to_collision(ranges, kAngleMin, kAngleInc, 2.0), 2.0, 1e-9);
  EXPECT_NEAR(min_time_to_collision(ranges, kAngleMin, kAngleInc, 8.0), 0.5, 1e-9);
}

TEST(MinTimeToCollision, StationaryCarNeverCollides)
{
  const std::vector<float> ranges{0.2f, 0.2f, 0.2f, 0.2f, 0.2f};
  EXPECT_EQ(min_time_to_collision(ranges, kAngleMin, kAngleInc, 0.0), kInf);
}

TEST(MinTimeToCollision, ObliqueBeamUsesCosineOfItsAngle)
{
  // Only the 45 degree beam sees something: closing speed is v * cos(45).
  const std::vector<float> ranges{50.0f, 50.0f, 50.0f, 1.0f, 50.0f};
  const double expected = 1.0 / (3.0 * std::cos(M_PI / 4.0));
  EXPECT_NEAR(min_time_to_collision(ranges, kAngleMin, kAngleInc, 3.0), expected, 1e-6);
}

TEST(MinTimeToCollision, WallBesideTheCarIsIgnored)
{
  // Driving along a wall 0.3 m to the side must not trigger the brake.
  // A two beam scan at exactly -90 and +90 degrees: cos is 0 (or a hair under).
  const std::vector<float> ranges{0.3f, 0.3f};
  const double ttc = min_time_to_collision(ranges, -M_PI / 2.0, M_PI, 5.0);
  EXPECT_GT(ttc, 1e6);
}

TEST(MinTimeToCollision, ReversingOnlyLooksBehind)
{
  // Full 360 scan: index 0 is straight behind (-180), index 2 straight ahead.
  const std::vector<float> ranges{1.0f, 9.0f, 0.5f, 9.0f};
  const double ttc = min_time_to_collision(ranges, -M_PI, M_PI / 2.0, -2.0);
  EXPECT_NEAR(ttc, 0.5, 1e-6);  // 1.0 m behind at 2 m/s, the 0.5 m ahead is ignored
}

TEST(MinTimeToCollision, InvalidReturnsAreSkipped)
{
  const std::vector<float> ranges{
    kNaN, std::numeric_limits<float>::infinity(), 0.01f, 40.0f, 6.0f};
  // 0.01 is under range_min and 40 is over range_max, so only the last beam
  // (pointing 90 degrees left, not closing) is valid: no collision course.
  const double ttc = min_time_to_collision(ranges, kAngleMin, kAngleInc, 2.0, 0.05, 30.0);
  EXPECT_GT(ttc, 1e6);
}

TEST(MinTimeToCollision, EmptyScanIsSafeNotACrash)
{
  EXPECT_EQ(min_time_to_collision({}, kAngleMin, kAngleInc, 2.0), kInf);
}

TEST(MinTimeToCollision, RangeOffsetMeasuresFromTheBumper)
{
  const std::vector<float> ranges{10.0f, 10.0f, 1.0f, 10.0f, 10.0f};
  EXPECT_NEAR(
    min_time_to_collision(ranges, kAngleMin, kAngleInc, 2.0, 0.0, 30.0, 0.2), 0.4, 1e-6);
  // Obstacle already inside the offset: collision is now.
  EXPECT_EQ(min_time_to_collision(ranges, kAngleMin, kAngleInc, 2.0, 0.0, 30.0, 1.5), 0.0);
}

TEST(BrakeDecision, DebounceNeedsConsecutiveHits)
{
  BrakeDecision::Config config;
  config.ttc_threshold = 0.5;
  config.trigger_count = 3;
  BrakeDecision decision(config);

  EXPECT_FALSE(decision.update(0.1));
  EXPECT_FALSE(decision.update(0.1));
  EXPECT_FALSE(decision.update(2.0));  // streak broken
  EXPECT_FALSE(decision.update(0.1));
  EXPECT_FALSE(decision.update(0.1));
  EXPECT_TRUE(decision.update(0.1));
}

TEST(BrakeDecision, LatchHoldsUntilReset)
{
  BrakeDecision::Config config;
  config.ttc_threshold = 0.5;
  config.trigger_count = 1;
  config.latch = true;
  BrakeDecision decision(config);

  EXPECT_TRUE(decision.update(0.2));
  // The car has stopped, TTC is infinite, the brake must stay on.
  EXPECT_TRUE(decision.update(kInf));
  EXPECT_TRUE(decision.update(kInf));
  decision.reset();
  EXPECT_FALSE(decision.update(kInf));
}

TEST(BrakeDecision, HysteresisReleasesOnlyAboveReleaseThreshold)
{
  BrakeDecision::Config config;
  config.ttc_threshold = 0.5;
  config.release_threshold = 1.5;
  config.trigger_count = 1;
  config.latch = false;
  BrakeDecision decision(config);

  EXPECT_TRUE(decision.update(0.3));
  EXPECT_TRUE(decision.update(0.9));   // above trigger, below release
  EXPECT_FALSE(decision.update(2.0));  // clear
  EXPECT_FALSE(decision.update(0.9));  // and it does not re-trigger in the band
}

TEST(BrakeDecision, ApproachingWallTriggersBeforeImpact)
{
  // Simulate driving at a wall at 4 m/s with a 250 Hz scan.
  BrakeDecision decision;  // defaults: 0.4 s, 2 hits, latched
  const double speed = 4.0;
  const double dt = 1.0 / 250.0;
  double distance = 10.0;
  double distance_at_trigger = -1.0;
  while (distance > 0.0) {
    const std::vector<float> ranges{static_cast<float>(distance)};
    if (decision.update(min_time_to_collision(ranges, 0.0, 0.0, speed))) {
      distance_at_trigger = distance;
      break;
    }
    distance -= speed * dt;
  }
  // 0.4 s at 4 m/s is 1.6 m; allow one debounce scan of travel.
  EXPECT_NEAR(distance_at_trigger, 1.6, 0.05);
}
