// Wall following: geometry and PID, free of ROS so it can be unit tested.
#ifndef F1TENTH_WALL_FOLLOW__WALL_FOLLOW_HPP_
#define F1TENTH_WALL_FOLLOW__WALL_FOLLOW_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace f1tenth_wall_follow
{

/// Range of the beam closest to `angle` (radians, 0 = straight ahead,
/// positive = left). If that beam is NaN or infinite the nearest valid beam
/// within `search` indices is used. Returns NaN when nothing valid is nearby
/// or the angle is outside the scan.
inline double range_at_angle(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double angle,
  int search = 5)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  if (ranges.empty() || angle_increment <= 0.0) {
    return nan;
  }
  const long n = static_cast<long>(ranges.size());
  const long center = std::lround((angle - angle_min) / angle_increment);
  if (center < 0 || center >= n) {
    return nan;
  }
  for (long offset = 0; offset <= search; ++offset) {
    for (const long i : {center - offset, center + offset}) {
      if (i >= 0 && i < n && std::isfinite(ranges[static_cast<std::size_t>(i)])) {
        return static_cast<double>(ranges[static_cast<std::size_t>(i)]);
      }
    }
  }
  return nan;
}

struct WallEstimate
{
  double alpha;            ///< car heading relative to the wall (rad), + = nosing toward it
  double distance;         ///< perpendicular distance to the wall now (m)
  double future_distance;  ///< distance after driving `lookahead` metres on this heading
};

/// Estimate the wall from two beams on the same side of the car.
///
/// `b` is the beam perpendicular to the car (90 degrees to the side) and `a`
/// is the beam `theta` radians forward of it (0 < theta < 90 degrees).
///
///        wall  ----------------------------
///                     \        |
///                    a \       | b
///                       \theta |
///                        \     |
///                         [car] -> heading
///
///   alpha = atan((a cos(theta) - b) / (a sin(theta)))
///   distance = b cos(alpha)
///   future_distance = distance - lookahead * sin(alpha)
///
/// Following the future distance instead of the current one is what stops
/// the car from reacting too late at speed.
inline WallEstimate estimate_wall(double a, double b, double theta, double lookahead)
{
  WallEstimate estimate;
  estimate.alpha = std::atan2(b - a * std::cos(theta), a * std::sin(theta));
  estimate.distance = b * std::cos(estimate.alpha);
  estimate.future_distance = estimate.distance - lookahead * std::sin(estimate.alpha);
  return estimate;
}

/// PID with the two additions every real one needs: a clamped integral
/// (anti windup) and a low-pass filter on the derivative.
///
/// The derivative filter matters here. A lidar publishes at hundreds of hertz,
/// so dt is a few milliseconds and a raw (error - previous) / dt turns
/// centimetre noise, or a doorway appearing in the wall, into a huge kick.
/// `derivative_time_constant` is the filter's time constant in seconds; 0
/// disables the filter.
class Pid
{
public:
  Pid(
    double kp, double ki, double kd, double integral_limit = 1.0,
    double derivative_time_constant = 0.0)
  : kp_(kp), ki_(ki), kd_(kd), integral_limit_(std::abs(integral_limit)),
    derivative_time_constant_(std::max(0.0, derivative_time_constant)) {}

  double update(double error, double dt)
  {
    if (has_previous_ && dt > 0.0) {
      const double raw = (error - previous_error_) / dt;
      const double blend = dt / (derivative_time_constant_ + dt);
      derivative_ += blend * (raw - derivative_);
    }
    if (dt > 0.0) {
      integral_ = std::clamp(integral_ + error * dt, -integral_limit_, integral_limit_);
    }
    previous_error_ = error;
    has_previous_ = true;
    return kp_ * error + ki_ * integral_ + kd_ * derivative_;
  }

  void reset()
  {
    integral_ = 0.0;
    derivative_ = 0.0;
    previous_error_ = 0.0;
    has_previous_ = false;
  }

  double integral() const {return integral_;}
  double derivative() const {return derivative_;}

private:
  double kp_;
  double ki_;
  double kd_;
  double integral_limit_;
  double derivative_time_constant_;
  double integral_{0.0};
  double derivative_{0.0};
  double previous_error_{0.0};
  bool has_previous_{false};
};

/// Closest valid return between two angles (radians), +infinity if none.
inline double closest_in_sector(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double from, double to)
{
  double closest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double angle = angle_min + static_cast<double>(i) * angle_increment;
    const double r = static_cast<double>(ranges[i]);
    if (angle >= from && angle <= to && std::isfinite(r) && r > 0.0) {
      closest = std::min(closest, r);
    }
  }
  return closest;
}

/// Mean of the valid returns between two angles, capped at `cap` metres each
/// so one long beam down a corridor does not dominate. 0 if there are none.
inline double mean_in_sector(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double from, double to, double cap = 5.0)
{
  double sum = 0.0;
  int count = 0;
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double angle = angle_min + static_cast<double>(i) * angle_increment;
    const double r = static_cast<double>(ranges[i]);
    if (angle >= from && angle <= to && std::isfinite(r) && r > 0.0) {
      sum += std::min(r, cap);
      ++count;
    }
  }
  return count > 0 ? sum / count : 0.0;
}

struct SpeedSchedule
{
  double straight_speed{1.5};  ///< |steer| under 10 degrees
  double gentle_speed{1.0};    ///< |steer| between 10 and 20 degrees
  double sharp_speed{0.5};     ///< anything sharper
};

/// The F1TENTH lab 3 speed rule: the harder the car is turning, the slower it goes.
inline double speed_for_steering(double steering_angle, const SpeedSchedule & schedule)
{
  const double magnitude = std::abs(steering_angle);
  if (magnitude < 10.0 * M_PI / 180.0) {
    return schedule.straight_speed;
  }
  if (magnitude < 20.0 * M_PI / 180.0) {
    return schedule.gentle_speed;
  }
  return schedule.sharp_speed;
}

struct WallFollowConfig
{
  bool follow_left{true};
  double desired_distance{0.9};
  double lookahead{0.6};
  double theta{50.0 * M_PI / 180.0};
  double max_steering{0.4189};  ///< 24 degrees, the F1TENTH servo limit
  double kp{1.0};
  double ki{0.0};
  double kd{0.1};
  double derivative_time_constant{0.1};  ///< low-pass on the D term (s)
  /// The distance error is clamped to +-max_error before the PID sees it. When
  /// the wall suddenly drops away (a doorway, an alcove, a side corridor) the
  /// raw error jumps by metres; clamped, the car drifts toward the opening
  /// instead of diving into it.
  double max_error{0.3};
  /// Front guard: if anything in the cone +-front_half_angle ahead is closer
  /// than front_clearance, stop following and turn at full lock toward
  /// whichever side has more room. This is what gets the car round a concave
  /// corner (wall straight ahead), back out of an alcove it has started to
  /// drift into, and away from the outside wall if it runs wide. 0 disables it.
  double front_clearance{0.9};
  double front_half_angle{20.0 * M_PI / 180.0};
  SpeedSchedule speeds{};
};

struct DriveCommand
{
  double steering_angle{0.0};
  double speed{0.0};
  bool valid{false};  ///< false when the scan had no usable wall beams
  bool front_guard{false};  ///< true when the front guard overrode the PID
  double error{0.0};  ///< metres too far from (+) or too close to (-) the wall
};

/// Whole controller: scan in, steering and speed out.
class WallFollower
{
public:
  explicit WallFollower(const WallFollowConfig & config)
  : config_(config),
    pid_(config.kp, config.ki, config.kd, 1.0, config.derivative_time_constant) {}

  DriveCommand update(
    const std::vector<float> & ranges, double angle_min, double angle_increment, double dt)
  {
    DriveCommand command;
    const double side = config_.follow_left ? 1.0 : -1.0;
    const double b = range_at_angle(ranges, angle_min, angle_increment, side * M_PI / 2.0);
    const double a = range_at_angle(
      ranges, angle_min, angle_increment, side * (M_PI / 2.0 - config_.theta));
    if (!std::isfinite(a) || !std::isfinite(b)) {
      return command;  // valid stays false, the node keeps the last command
    }

    const WallEstimate wall = estimate_wall(a, b, config_.theta, config_.lookahead);
    // Positive error = too far from the wall = steer toward it.
    command.error = std::clamp(
      wall.future_distance - config_.desired_distance, -config_.max_error, config_.max_error);
    const double correction = pid_.update(command.error, dt);
    // Toward a left wall is a positive (counter clockwise) steering angle.
    command.steering_angle =
      std::clamp(side * correction, -config_.max_steering, config_.max_steering);

    if (config_.front_clearance > 0.0 &&
      closest_in_sector(
        ranges, angle_min, angle_increment,
        -config_.front_half_angle, config_.front_half_angle) < config_.front_clearance)
    {
      const double lo = config_.front_half_angle;
      const double hi = 80.0 * M_PI / 180.0;
      const double room_left = mean_in_sector(ranges, angle_min, angle_increment, lo, hi);
      const double room_right = mean_in_sector(ranges, angle_min, angle_increment, -hi, -lo);
      command.steering_angle =
        room_left >= room_right ? config_.max_steering : -config_.max_steering;
      command.front_guard = true;
    }
    command.speed = speed_for_steering(command.steering_angle, config_.speeds);
    command.valid = true;
    return command;
  }

  const WallFollowConfig & config() const {return config_;}

private:
  WallFollowConfig config_;
  Pid pid_;
};

}  // namespace f1tenth_wall_follow

#endif  // F1TENTH_WALL_FOLLOW__WALL_FOLLOW_HPP_
