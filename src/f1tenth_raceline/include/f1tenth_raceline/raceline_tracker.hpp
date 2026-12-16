// Follows a racing line: a closed list of (x, y, speed) points.
//
// Steering is pure pursuit on a target point a speed-dependent distance ahead
// on the line. Speed comes from the line's own velocity profile, read a short
// time ahead so the car starts braking before the corner, not in it.
//
// Free of ROS so it can be unit tested on its own.
#ifndef F1TENTH_RACELINE__RACELINE_TRACKER_HPP_
#define F1TENTH_RACELINE__RACELINE_TRACKER_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace f1tenth_raceline
{

struct LinePoint
{
  double x{0.0};
  double y{0.0};
  double speed{0.0};
};

struct TrackerConfig
{
  double wheelbase{0.33};          // m, F1TENTH car
  double min_lookahead{0.8};       // m
  double max_lookahead{3.0};       // m
  double lookahead_gain{0.15};     // s: lookahead = min + gain * speed
  double max_steering{0.4189};     // rad, the car's steering limit
  // rad per m/s^2 of lateral acceleration. Pure pursuit assumes the tyres do
  // not slip; at speed the front tyres slip more than the rears and the car
  // runs wide. This adds the extra steering a cornering car needs:
  // steering = atan(wheelbase * curvature) + gradient * speed^2 * curvature.
  // 0 = plain pure pursuit.
  double understeer_gradient{0.0};
  double speed_scale{1.0};         // multiplies the line's speed profile
  double speed_preview{0.15};      // s: read the speed profile this far ahead
  double min_speed{0.5};           // m/s, so the car can always pull away
  // m/s: never ask for more than this above the measured speed. A speed
  // controller turns a big gap into full throttle; capping the gap keeps the
  // launch and corner exits within the traction the profile assumed. 0 = off.
  double max_speed_lead{1.2};
  // Further than `rejoin_distance` from the line, drive at `rejoin_speed`
  // until the car is back on it. The speed profile only makes sense on the line.
  double rejoin_distance{0.35};    // m
  double rejoin_speed{2.0};        // m/s
  double relocalize_distance{3.0}; // m: further than this, search the whole line
  std::size_t search_window{80};   // points searched ahead of the last match
};

struct Command
{
  double steering_angle{0.0};
  double speed{0.0};
  std::size_t nearest_index{0};
  std::size_t target_index{0};
  double cross_track_error{0.0};  // m, distance from the car to the nearest line point
  double lookahead{0.0};
};

// Reads "x,y,speed" rows. A header line and blank lines are skipped.
inline std::vector<LinePoint> parse_line(std::istream & input)
{
  std::vector<LinePoint> points;
  std::string row;
  while (std::getline(input, row)) {
    if (!row.empty() && row.back() == '\r') {
      row.pop_back();
    }
    if (row.empty()) {
      continue;
    }
    std::stringstream cells(row);
    std::string cell;
    double values[3];
    int count = 0;
    bool numeric = true;
    while (count < 3 && std::getline(cells, cell, ',')) {
      try {
        std::size_t used = 0;
        values[count] = std::stod(cell, &used);
        ++count;
      } catch (const std::exception &) {
        numeric = false;
        break;
      }
    }
    if (!numeric) {
      if (points.empty()) {
        continue;  // header
      }
      throw std::runtime_error("racing line: bad row '" + row + "'");
    }
    if (count != 3) {
      throw std::runtime_error("racing line: expected x,y,speed, got '" + row + "'");
    }
    points.push_back({values[0], values[1], values[2]});
  }
  return points;
}

inline std::vector<LinePoint> load_line(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("racing line: cannot open '" + path + "'");
  }
  auto points = parse_line(file);
  if (points.size() < 3) {
    throw std::runtime_error("racing line: '" + path + "' has fewer than 3 points");
  }
  return points;
}

inline double yaw_from_quaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

class RacelineTracker
{
public:
  RacelineTracker(TrackerConfig config, std::vector<LinePoint> line)
  : config_(config), line_(std::move(line))
  {
    if (line_.size() < 3) {
      throw std::invalid_argument("racing line needs at least 3 points");
    }
    // spacing_[i] is the distance from point i to point i + 1 (closed loop).
    spacing_.resize(line_.size());
    for (std::size_t i = 0; i < line_.size(); ++i) {
      const auto & a = line_[i];
      const auto & b = line_[(i + 1) % line_.size()];
      spacing_[i] = std::hypot(b.x - a.x, b.y - a.y);
    }
  }

  const std::vector<LinePoint> & line() const {return line_;}
  const TrackerConfig & config() const {return config_;}

  // Pose in the line's frame, yaw in radians, measured forward speed in m/s.
  Command update(double x, double y, double yaw, double measured_speed)
  {
    Command command;
    command.nearest_index = locate(x, y, command.cross_track_error);

    const double speed_now = std::max(0.0, measured_speed);
    command.lookahead = std::clamp(
      config_.min_lookahead + config_.lookahead_gain * speed_now,
      config_.min_lookahead, config_.max_lookahead);

    // First point along the line that is at least one lookahead away from the car.
    std::size_t target = command.nearest_index;
    double target_distance = 0.0;
    for (std::size_t step = 0; step < line_.size(); ++step) {
      target = (command.nearest_index + step) % line_.size();
      target_distance = std::hypot(line_[target].x - x, line_[target].y - y);
      if (target_distance >= command.lookahead) {
        break;
      }
    }
    command.target_index = target;

    // Target in the car's frame: forward is +x, left is +y.
    const double dx = line_[target].x - x;
    const double dy = line_[target].y - y;
    const double lateral = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const double chord_squared = std::max(target_distance * target_distance, 1e-6);
    // Pure pursuit: curvature of the arc through the target is 2 * lateral / chord^2.
    const double arc_curvature = 2.0 * lateral / chord_squared;
    const double steering = std::atan(config_.wheelbase * arc_curvature) +
      config_.understeer_gradient * speed_now * speed_now * arc_curvature;
    command.steering_angle = std::clamp(steering, -config_.max_steering, config_.max_steering);

    // Slowest profile speed between here and `speed_preview` seconds ahead.
    const double preview_distance = speed_now * config_.speed_preview;
    double slowest = line_[command.nearest_index].speed;
    double travelled = 0.0;
    for (std::size_t i = command.nearest_index; travelled < preview_distance; ) {
      travelled += spacing_[i];
      i = (i + 1) % line_.size();
      slowest = std::min(slowest, line_[i].speed);
      if (i == command.nearest_index) {
        break;
      }
    }
    double speed = config_.speed_scale * slowest;
    if (config_.max_speed_lead > 0.0) {
      speed = std::min(speed, speed_now + config_.max_speed_lead);
    }
    if (command.cross_track_error > config_.rejoin_distance) {
      speed = std::min(speed, config_.rejoin_speed);
    }
    command.speed = std::max(config_.min_speed, speed);
    return command;
  }

private:
  // Index of the nearest line point. Searches a window ahead of the previous
  // match so a line that passes close to itself cannot steal the match.
  std::size_t locate(double x, double y, double & distance)
  {
    const auto squared = [&](std::size_t i) {
        const double dx = line_[i].x - x;
        const double dy = line_[i].y - y;
        return dx * dx + dy * dy;
      };
    std::size_t best = 0;
    double best_squared = std::numeric_limits<double>::max();
    if (located_) {
      const std::size_t window = std::min(config_.search_window, line_.size());
      // Start a few points behind in case the car was pushed backwards.
      const std::size_t back = std::min<std::size_t>(5, line_.size() - 1);
      for (std::size_t step = 0; step < window + back; ++step) {
        const std::size_t i = (last_index_ + line_.size() - back + step) % line_.size();
        const double d = squared(i);
        if (d < best_squared) {
          best_squared = d;
          best = i;
        }
      }
    }
    const double limit = config_.relocalize_distance * config_.relocalize_distance;
    if (!located_ || best_squared > limit) {
      best_squared = std::numeric_limits<double>::max();
      for (std::size_t i = 0; i < line_.size(); ++i) {
        const double d = squared(i);
        if (d < best_squared) {
          best_squared = d;
          best = i;
        }
      }
    }
    located_ = true;
    last_index_ = best;
    distance = std::sqrt(best_squared);
    return best;
  }

  TrackerConfig config_;
  std::vector<LinePoint> line_;
  std::vector<double> spacing_;
  bool located_{false};
  std::size_t last_index_{0};
};

}  // namespace f1tenth_raceline

#endif  // F1TENTH_RACELINE__RACELINE_TRACKER_HPP_
