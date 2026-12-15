// Time-to-collision maths for automatic emergency braking.
//
// Everything in this header is plain C++ with no ROS dependency so it can be
// unit tested without a running graph.
#ifndef F1TENTH_AEB__TTC_HPP_
#define F1TENTH_AEB__TTC_HPP_

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace f1tenth_aeb
{

/// Smallest time-to-collision over every beam of a planar laser scan.
///
/// For a car moving along its x axis at `speed`, the beam at angle theta sees
/// its range shrink at speed * cos(theta). Beams that are opening (range rate
/// <= 0) can never collide and are skipped, which also makes the same formula
/// work in reverse: with a negative speed only the rear beams count.
///
/// `range_offset` is subtracted from every range before the division. Set it
/// to the distance from the lidar to the bumper so the result is the time
/// until the body of the car, not the sensor, reaches the obstacle.
///
/// Returns +infinity when nothing is on a collision course.
inline double min_time_to_collision(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double speed,
  double range_min = 0.0,
  double range_max = std::numeric_limits<double>::infinity(),
  double range_offset = 0.0)
{
  double best = std::numeric_limits<double>::infinity();
  if (speed == 0.0 || !std::isfinite(speed)) {
    return best;
  }
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double r = static_cast<double>(ranges[i]);
    // Invalid returns (NaN, inf, outside the sensor's rated band) carry no
    // obstacle information. Dropping them is safer than treating a NaN as 0.
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }
    const double theta = angle_min + static_cast<double>(i) * angle_increment;
    const double closing_speed = speed * std::cos(theta);
    if (closing_speed <= 0.0) {
      continue;
    }
    const double distance = r - range_offset;
    const double ttc = distance <= 0.0 ? 0.0 : distance / closing_speed;
    if (ttc < best) {
      best = ttc;
    }
  }
  return best;
}

/// Turns a stream of TTC readings into a brake / no-brake decision.
///
/// * Debounce: braking only starts after `trigger_count` consecutive readings
///   below `ttc_threshold`, so one noisy scan cannot stop the car.
/// * Hysteresis: once braking, TTC has to rise above `release_threshold`
///   (>= ttc_threshold) before the brake lets go.
/// * Latch: with `latch` set the brake never releases by itself. A stopped
///   car has an infinite TTC, so without the latch a controller that is still
///   commanding speed would simply drive at the obstacle again.
class BrakeDecision
{
public:
  struct Config
  {
    double ttc_threshold{0.4};
    double release_threshold{1.0};
    int trigger_count{2};
    bool latch{true};
  };

  BrakeDecision() = default;
  explicit BrakeDecision(const Config & config)
  : config_(config) {}

  /// Feed one TTC reading, get back whether the brake should be applied.
  bool update(double ttc)
  {
    if (ttc < config_.ttc_threshold) {
      if (hits_ < config_.trigger_count) {
        ++hits_;
      }
      if (hits_ >= config_.trigger_count) {
        braking_ = true;
      }
    } else {
      hits_ = 0;
      if (braking_ && !config_.latch && ttc > config_.release_threshold) {
        braking_ = false;
      }
    }
    return braking_;
  }

  /// Clear a latched brake (wired to the ~/reset service in the node).
  void reset()
  {
    braking_ = false;
    hits_ = 0;
  }

  bool braking() const {return braking_;}
  const Config & config() const {return config_;}

private:
  Config config_{};
  int hits_{0};
  bool braking_{false};
};

}  // namespace f1tenth_aeb

#endif  // F1TENTH_AEB__TTC_HPP_
