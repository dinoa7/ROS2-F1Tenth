// Follow-the-gap reactive planner, free of ROS so it can be unit tested.
//
// Pipeline, one scan at a time:
//   1. preprocess      crop to the forward field of view, clean and smooth
//   2. disparities     widen every obstacle edge by half the car's width
//   3. safety bubble   blank out the beams around the closest obstacle
//   4. max gap         longest run of beams that are still free
//   5. best point      aim at the deepest part of that gap
//   6. side guard      never turn into a wall that is right beside the car
//   7. speed           slow down for sharp steering or a short view ahead
#ifndef F1TENTH_GAP_FOLLOW__GAP_FOLLOW_HPP_
#define F1TENTH_GAP_FOLLOW__GAP_FOLLOW_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace f1tenth_gap_follow
{

struct GapFollowConfig
{
  double fov{M_PI};              ///< forward field of view to consider (rad, total)
  double max_range{6.0};         ///< ranges are clipped to this (m)
  int smoothing_window{5};       ///< moving average width (beams, odd)
  double bubble_radius{0.45};     ///< safety bubble around the closest point (m)
  double car_half_width{0.3};   ///< half width plus margin, for disparities (m)
  double disparity_threshold{0.2};  ///< range jump that counts as an edge (m)
  double free_threshold{1.2};    ///< a beam is "free" if it reads further than this (m)
  double plateau_ratio{0.9};     ///< beams within this fraction of the gap's max are "deep"
  double max_steering{0.4189};   ///< 24 degrees
  double steering_gain{1.0};     ///< steering = gain * angle to the best point
  double side_clearance{0.45};   ///< do not turn toward a wall closer than this beside the car (m)
  double max_speed{5.0};
  double min_speed{1.5};
  double slow_distance{1.0};     ///< at or under this clearance ahead drive min_speed (m)
  double fast_distance{5.0};     ///< at or over this clearance ahead drive max_speed (m)
};

/// The slice of the scan being used: `ranges[i]` is at `angle_min + i * angle_increment`.
struct ProcessedScan
{
  std::vector<double> ranges;
  double angle_min{0.0};
  double angle_increment{0.0};

  double angle_of(std::size_t i) const
  {
    return angle_min + static_cast<double>(i) * angle_increment;
  }
};

struct Gap
{
  std::size_t start{0};  ///< first free index
  std::size_t end{0};    ///< one past the last free index
  std::size_t size() const {return end - start;}
  bool empty() const {return end <= start;}
};

/// Step 1: crop to +-fov/2, replace invalid returns, clip, then smooth.
/// NaN is treated as "no return" = far away, which is how the Hokuyo reports
/// open space. Zero or negative readings are sensor errors and are also far.
inline ProcessedScan preprocess(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  const GapFollowConfig & config)
{
  ProcessedScan out;
  out.angle_increment = angle_increment;
  if (ranges.empty() || angle_increment <= 0.0) {
    return out;
  }
  const long n = static_cast<long>(ranges.size());
  long first = static_cast<long>(std::ceil((-config.fov / 2.0 - angle_min) / angle_increment));
  long last = static_cast<long>(std::floor((config.fov / 2.0 - angle_min) / angle_increment));
  first = std::clamp(first, 0L, n - 1);
  last = std::clamp(last, 0L, n - 1);
  if (last < first) {
    return out;
  }
  out.angle_min = angle_min + static_cast<double>(first) * angle_increment;

  std::vector<double> clean(static_cast<std::size_t>(last - first + 1));
  for (long i = first; i <= last; ++i) {
    const double r = static_cast<double>(ranges[static_cast<std::size_t>(i)]);
    const bool valid = std::isfinite(r) && r > 0.0;
    clean[static_cast<std::size_t>(i - first)] = valid ? std::min(r, config.max_range) :
      config.max_range;
  }

  // Centered moving average. Shrinks at the edges instead of padding.
  const long half = std::max(0, config.smoothing_window / 2);
  const long m = static_cast<long>(clean.size());
  out.ranges.resize(clean.size());
  for (long i = 0; i < m; ++i) {
    const long lo = std::max(0L, i - half);
    const long hi = std::min(m - 1, i + half);
    double sum = 0.0;
    for (long j = lo; j <= hi; ++j) {
      sum += clean[static_cast<std::size_t>(j)];
    }
    out.ranges[static_cast<std::size_t>(i)] = sum / static_cast<double>(hi - lo + 1);
  }
  return out;
}

/// Step 2: disparity extension.
/// Wherever two neighbouring beams differ by more than the threshold there is
/// an obstacle edge. The lidar sees past the edge but the car is not a point,
/// so the near range is painted over the far side for as many beams as half
/// the car's width covers at that distance. Without this the car aims at the
/// very edge of a corner and clips it.
inline void extend_disparities(ProcessedScan & scan, const GapFollowConfig & config)
{
  const std::vector<double> original = scan.ranges;
  const long n = static_cast<long>(original.size());
  if (scan.angle_increment <= 0.0) {
    return;
  }
  for (long i = 0; i + 1 < n; ++i) {
    const double left = original[static_cast<std::size_t>(i)];
    const double right = original[static_cast<std::size_t>(i + 1)];
    if (std::abs(left - right) < config.disparity_threshold) {
      continue;
    }
    const double near = std::min(left, right);
    const double half_angle = std::atan2(config.car_half_width, std::max(near, 1e-3));
    const long count = static_cast<long>(std::ceil(half_angle / scan.angle_increment));
    // Paint toward the far side of the edge.
    const long step = left < right ? 1 : -1;
    long j = left < right ? i + 1 : i;
    for (long k = 0; k < count && j >= 0 && j < n; ++k, j += step) {
      double & r = scan.ranges[static_cast<std::size_t>(j)];
      r = std::min(r, near);
    }
  }
}

/// Step 3: zero every beam that falls inside a circle of `bubble_radius`
/// around the closest return. Returns the index of that closest return.
inline std::size_t apply_safety_bubble(ProcessedScan & scan, const GapFollowConfig & config)
{
  if (scan.ranges.empty()) {
    return 0;
  }
  const auto closest_it = std::min_element(scan.ranges.begin(), scan.ranges.end());
  const long closest = static_cast<long>(closest_it - scan.ranges.begin());
  const double distance = std::max(*closest_it, 1e-3);
  const long n = static_cast<long>(scan.ranges.size());
  long spread = n;
  if (scan.angle_increment > 0.0) {
    // Half angle the bubble covers as seen from the lidar. Once the obstacle
    // is inside the bubble this saturates at 90 degrees: everything on the
    // obstacle's side is blanked and the far side stays open as a way out.
    const double half_angle = std::asin(std::min(1.0, config.bubble_radius / distance));
    spread = static_cast<long>(std::ceil(half_angle / scan.angle_increment));
  }
  const long lo = std::max(0L, closest - spread);
  const long hi = std::min(n - 1, closest + spread);
  for (long i = lo; i <= hi; ++i) {
    scan.ranges[static_cast<std::size_t>(i)] = 0.0;
  }
  return static_cast<std::size_t>(closest);
}

/// Step 4: longest run of consecutive beams reading further than `threshold`.
/// Ties go to the run with the larger total depth.
inline Gap find_max_gap(const std::vector<double> & ranges, double threshold)
{
  Gap best;
  double best_depth = -1.0;
  std::size_t i = 0;
  while (i < ranges.size()) {
    if (ranges[i] <= threshold) {
      ++i;
      continue;
    }
    Gap gap;
    gap.start = i;
    double depth = 0.0;
    while (i < ranges.size() && ranges[i] > threshold) {
      depth += ranges[i];
      ++i;
    }
    gap.end = i;
    if (gap.size() > best.size() || (gap.size() == best.size() && depth > best_depth)) {
      best = gap;
      best_depth = depth;
    }
  }
  return best;
}

/// Step 5: the beam to aim at inside a gap.
/// "The furthest point" is noisy: with clipped ranges many beams tie and the
/// first one wins, which is usually the edge of the gap. Instead take every
/// beam within `plateau_ratio` of the gap's maximum, find the longest run of
/// those, and aim at its middle.
inline std::size_t find_best_point(
  const std::vector<double> & ranges, const Gap & gap, double plateau_ratio)
{
  if (gap.empty()) {
    return ranges.size() / 2;
  }
  double deepest = 0.0;
  for (std::size_t i = gap.start; i < gap.end; ++i) {
    deepest = std::max(deepest, ranges[i]);
  }
  const Gap plateau = find_max_gap(
    std::vector<double>(ranges.begin() + static_cast<long>(gap.start),
    ranges.begin() + static_cast<long>(gap.end)),
    deepest * plateau_ratio - 1e-9);
  if (plateau.empty()) {
    return gap.start + gap.size() / 2;
  }
  return gap.start + plateau.start + (plateau.size() - 1) / 2;
}

/// Step 6: closest valid return in the side sector of the raw scan, from 60 to
/// 135 degrees on the left (`left` true) or right. The planner only looks at
/// the forward field of view, so mid-corner the inside wall drops out of what
/// it can see while still being centimetres from the rear wheel. Returns
/// +infinity when the scan does not cover that sector.
inline double side_distance(
  const std::vector<float> & ranges, double angle_min, double angle_increment, bool left)
{
  double closest = std::numeric_limits<double>::infinity();
  if (angle_increment <= 0.0) {
    return closest;
  }
  const double sign = left ? 1.0 : -1.0;
  const double from = 60.0 * M_PI / 180.0;
  const double to = 135.0 * M_PI / 180.0;
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double angle = sign * (angle_min + static_cast<double>(i) * angle_increment);
    const double r = static_cast<double>(ranges[i]);
    if (angle >= from && angle <= to && std::isfinite(r) && r > 0.0) {
      closest = std::min(closest, r);
    }
  }
  return closest;
}

/// Step 7: linear speed between min and max from the clearance straight
/// ahead, then scaled down by how hard the car is steering.
inline double speed_for(double steering_angle, double forward_clearance, const GapFollowConfig & c)
{
  double clearance_factor = 1.0;
  if (c.fast_distance > c.slow_distance) {
    clearance_factor = std::clamp(
      (forward_clearance - c.slow_distance) / (c.fast_distance - c.slow_distance), 0.0, 1.0);
  }
  const double steering_factor =
    c.max_steering > 0.0 ? 1.0 - std::min(std::abs(steering_angle) / c.max_steering, 1.0) : 1.0;
  return c.min_speed + (c.max_speed - c.min_speed) * clearance_factor * steering_factor;
}

struct DriveCommand
{
  double steering_angle{0.0};
  double speed{0.0};
  bool valid{false};          ///< false for an empty scan
  bool blocked{false};        ///< true when no gap was found (command is a stop)
  bool side_guard{false};     ///< true when a turn was cancelled by the side guard
  double target_angle{0.0};   ///< angle of the chosen beam (rad)
  double target_range{0.0};   ///< processed range of the chosen beam (m)
};

/// Whole planner: scan in, steering and speed out.
inline DriveCommand follow_the_gap(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  const GapFollowConfig & config)
{
  DriveCommand command;
  ProcessedScan scan = preprocess(ranges, angle_min, angle_increment, config);
  if (scan.ranges.empty()) {
    return command;
  }
  command.valid = true;

  // Clearance straight ahead, read before the bubble can zero it.
  const long center = std::lround(-scan.angle_min / scan.angle_increment);
  const std::size_t center_index = static_cast<std::size_t>(
    std::clamp(center, 0L, static_cast<long>(scan.ranges.size()) - 1));
  const double forward_clearance = scan.ranges[center_index];

  extend_disparities(scan, config);
  apply_safety_bubble(scan, config);

  // Prefer gaps that are properly open. In a tight spot where nothing reads
  // past free_threshold, fall back to anything outside the bubble that the
  // car could still physically move toward.
  Gap gap = find_max_gap(scan.ranges, config.free_threshold);
  if (gap.empty()) {
    gap = find_max_gap(scan.ranges, config.car_half_width);
  }
  if (gap.empty()) {
    command.blocked = true;  // boxed in: stop rather than guess
    return command;
  }

  const std::size_t best = find_best_point(scan.ranges, gap, config.plateau_ratio);
  command.target_angle = scan.angle_of(best);
  command.target_range = scan.ranges[best];
  command.steering_angle = std::clamp(
    config.steering_gain * command.target_angle, -config.max_steering, config.max_steering);

  // Side guard: hold the wheel straight rather than swing the tail into a
  // wall that is right beside the car.
  const bool turning_left = command.steering_angle > 0.0;
  if (command.steering_angle != 0.0 &&
    side_distance(ranges, angle_min, angle_increment, turning_left) < config.side_clearance)
  {
    command.steering_angle = 0.0;
    command.side_guard = true;
  }
  command.speed = speed_for(command.steering_angle, forward_clearance, config);
  return command;
}

}  // namespace f1tenth_gap_follow

#endif  // F1TENTH_GAP_FOLLOW__GAP_FOLLOW_HPP_
