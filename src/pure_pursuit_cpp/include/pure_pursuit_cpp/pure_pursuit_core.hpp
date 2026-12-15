// C++ port of pure_pursuit/pure_pursuit/pure_pursuit_node.py.
//
// This is a line-for-line port of the maths in the Python node, kept free of
// ROS so the two implementations can be replayed against each other on the
// same poses (see f1tenth_bringup/test/test_pure_pursuit_parity.py). Where the
// Python does something unusual the port does the same thing and says so,
// because matching the tuned behaviour of the original matters more here than
// tidying it up.
//
// Coordinate convention (inherited from the Python node): the waypoint CSV
// stores each point as (map y, map x), and the controller swaps the odometry
// axes on the way in so both agree. Inside the controller "y" is forward of
// the car and "x" is lateral.
#ifndef PURE_PURSUIT_CPP__PURE_PURSUIT_CORE_HPP_
#define PURE_PURSUIT_CPP__PURE_PURSUIT_CORE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace pure_pursuit_cpp
{

using Point = std::array<double, 2>;

// Same constants CPython's math.degrees / math.radians multiply by.
inline double to_degrees(double radians) {return radians * (180.0 / M_PI);}
inline double to_radians(double degrees) {return degrees * (M_PI / 180.0);}

/// Read a two column CSV of numbers. Blank lines are skipped.
inline std::vector<Point> load_csv(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open waypoint file '" + path + "'");
  }
  std::vector<Point> points;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(file, line)) {
    ++line_number;
    if (line.find_first_not_of(" \t\r\n") == std::string::npos) {
      continue;
    }
    std::stringstream stream(line);
    std::string first, second;
    if (!std::getline(stream, first, ',') || !std::getline(stream, second, ',')) {
      throw std::runtime_error(
              path + ":" + std::to_string(line_number) + ": expected two comma separated numbers");
    }
    try {
      points.push_back({std::stod(first), std::stod(second)});
    } catch (const std::exception &) {
      throw std::runtime_error(
              path + ":" + std::to_string(line_number) + ": not a number: '" + line + "'");
    }
  }
  return points;
}

/// Interpolate the raw waypoints into a dense closed loop, `wp_per_meter`
/// points per metre. Port of build_waypoints(): the loop starts by joining the
/// last raw point to the first so the track closes, and each segment is
/// sampled like numpy.linspace(..., endpoint=False).
inline std::vector<Point> build_waypoints(const std::vector<Point> & raw, int wp_per_meter)
{
  std::vector<Point> built;
  const std::size_t n = raw.size();
  if (n == 0) {
    return built;
  }
  for (std::size_t s = 0; s < n; ++s) {
    // Python: for i in range(-1, len(raw) - 1) pairs raw[i] with raw[i + 1].
    const Point & from = raw[(s + n - 1) % n];
    const Point & to = raw[s];
    const double x_len = std::abs(from[0] - to[0]);
    const double y_len = std::abs(from[1] - to[1]);
    const double dist = std::sqrt(x_len * x_len + y_len * y_len);
    const int num = static_cast<int>(std::ceil(dist * wp_per_meter));
    if (num <= 0) {
      continue;
    }
    const Point delta{to[0] - from[0], to[1] - from[1]};
    const Point step{delta[0] / num, delta[1] / num};
    // numpy.linspace switches formula when any component of the step is zero.
    // Mirrored here so both implementations produce bit-identical waypoints.
    const bool any_step_zero = step[0] == 0.0 || step[1] == 0.0;
    for (int k = 0; k < num; ++k) {
      Point p;
      for (int c = 0; c < 2; ++c) {
        const double offset = any_step_zero ?
          (static_cast<double>(k) / num) * delta[c] :
          static_cast<double>(k) * step[c];
        p[c] = offset + from[c];
      }
      built.push_back(p);
    }
  }
  return built;
}

struct Params
{
  double min_speed{1.0};
  double max_speed{1.0};
  double min_look_ahead{1.0};
  double max_look_ahead{1.0};
  int wp_per_meter{10};
  double max_turn_deg{20.0};
};

struct Command
{
  double steering_angle{0.0};  ///< rad, ROS convention (+ = left)
  double speed{0.0};           ///< m/s
  std::size_t waypoint_index{0};
};

class PurePursuitCore
{
public:
  PurePursuitCore(const Params & params, const std::vector<Point> & raw_waypoints)
  : params_(params),
    max_turn_rad_(to_radians(params.max_turn_deg)),
    adjusted_look_ahead_(params.min_look_ahead),
    waypoints_(build_waypoints(raw_waypoints, params.wp_per_meter))
  {
    if (waypoints_.empty()) {
      throw std::invalid_argument("pure pursuit needs at least one waypoint");
    }
  }

  /// One control step from an odometry pose. Port of pf_callback().
  /// `x`, `y` are the pose position and `qz`, `qw` the orientation quaternion
  /// components, exactly as they come off nav_msgs/Odometry.
  Command update(double x, double y, double qz, double qw)
  {
    // Yaw from the z/w quaternion components (planar rotation only).
    const double angle_deg = to_degrees(std::atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz));
    // Axes swapped on purpose, see the note at the top of this file.
    const double car_x = y;
    const double car_y = x;

    if (!initial_waypoint_set_) {
      initial_waypoint(angle_deg, car_x, car_y);
      initial_waypoint_set_ = true;
    }
    const auto [rotated_x, rotated_y] = check_next_waypoint(angle_deg, car_x, car_y);
    Command command = turn_angle(rotated_x, rotated_y);
    command.waypoint_index = current_index_;
    return command;
  }

  const std::vector<Point> & waypoints() const {return waypoints_;}
  std::size_t current_index() const {return current_index_;}
  double look_ahead() const {return adjusted_look_ahead_;}

  /// Waypoint `index` in the car frame: first = lateral (+ = right of the
  /// car), second = forward. Port of rotate_waypoint().
  std::pair<double, double> rotate_waypoint(
    double angle_deg, double car_x, double car_y, std::size_t index) const
  {
    const double wp_x = waypoints_[index][0] - car_x;
    const double wp_y = waypoints_[index][1] - car_y;
    const double sin_a = std::sin(to_radians(angle_deg));
    const double cos_a = std::cos(to_radians(angle_deg));
    const double rotated_x = -((cos_a * wp_x) - (sin_a * wp_y));
    const double rotated_y = (sin_a * wp_x) + (cos_a * wp_y);
    return {rotated_x, rotated_y};
  }

private:
  // Furthest waypoint that is in front of the car and inside the look-ahead
  // circle, searched over the whole track. Runs once at start up.
  void initial_waypoint(double angle_deg, double car_x, double car_y)
  {
    std::size_t initial = 0;
    double max_ahead = 0.0;
    for (std::size_t wp = 0; wp < waypoints_.size(); ++wp) {
      const auto [temp_x, temp_y] = rotate_waypoint(angle_deg, car_x, car_y, wp);
      if (temp_y > 0.0) {
        const double dist_sq = temp_x * temp_x + temp_y * temp_y;
        if (dist_sq <= adjusted_look_ahead_ * adjusted_look_ahead_) {
          const double dist = std::sqrt(dist_sq);
          if (dist > max_ahead) {
            max_ahead = dist;
            initial = wp;
          }
        }
      }
    }
    current_index_ = initial;
  }

  // Walk forward from the current waypoint and take the furthest one still
  // inside the look-ahead circle, stopping at the first one beyond it.
  std::pair<double, double> check_next_waypoint(double angle_deg, double car_x, double car_y)
  {
    std::pair<double, double> selected = rotate_waypoint(angle_deg, car_x, car_y, current_index_);
    std::size_t next = current_index_;
    double max_ahead = 0.0;
    const std::size_t n = waypoints_.size();

    for (std::size_t count = 0; count + 1 < n; ++count) {
      next = (next + 1) % n;
      const auto [temp_x, temp_y] = rotate_waypoint(angle_deg, car_x, car_y, next);
      if (temp_y > 0.0) {
        const double dist_sq = temp_x * temp_x + temp_y * temp_y;
        if (dist_sq <= adjusted_look_ahead_ * adjusted_look_ahead_) {
          const double dist = std::sqrt(dist_sq);
          if (dist > max_ahead) {
            max_ahead = dist;
            current_index_ = next;
            selected = {temp_x, temp_y};
          }
        } else {
          break;
        }
      }
    }
    return selected;
  }

  // Curvature to steering and speed. Port of turn_angle().
  Command turn_angle(double rotated_x, double rotated_y)
  {
    const double d2 = rotated_x * rotated_x + rotated_y * rotated_y;
    // The Python divides by d2 unguarded and would raise ZeroDivisionError if
    // the car sat exactly on its target waypoint. Here that case steers
    // straight instead. This is the one intentional difference in the port.
    const double angle_deg = d2 > 0.0 ? to_degrees((2.0 * rotated_x) / d2) : 0.0;

    // Clamp to +-40 then normalise to [-1, 1] (0.025 == 1 / 40) and scale by
    // the steering limit. Treating curvature as an angle in degrees is how the
    // original was tuned on the car, so it is kept as is.
    const double soft_angle = std::max(std::min(angle_deg, 40.0), -40.0) * 0.025;
    const double steer_angle = soft_angle * max_turn_rad_;

    double velocity;
    if (std::abs(steer_angle) >= to_radians(10.0)) {
      velocity = params_.min_speed;
      adjusted_look_ahead_ = params_.min_look_ahead;
    } else if (std::abs(steer_angle) >= to_radians(5.0)) {
      velocity = (params_.min_speed + params_.max_speed) / 2.0;
      adjusted_look_ahead_ = (params_.min_look_ahead + params_.max_look_ahead) / 2.0;
    } else {
      velocity = params_.max_speed;
      adjusted_look_ahead_ = params_.max_look_ahead;
    }

    Command command;
    command.speed = velocity;
    command.steering_angle = -steer_angle;
    return command;
  }

  Params params_;
  double max_turn_rad_;
  double adjusted_look_ahead_;
  bool initial_waypoint_set_{false};
  std::size_t current_index_{0};
  std::vector<Point> waypoints_;
};

}  // namespace pure_pursuit_cpp

#endif  // PURE_PURSUIT_CPP__PURE_PURSUIT_CORE_HPP_
