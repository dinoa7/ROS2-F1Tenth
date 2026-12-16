// Head-to-head racing: catch a slower car, pass it, and get back on the line.
//
// The planner wraps the racing line follower. Every update it looks at where
// the other car is relative to the racing line and picks one of three modes:
//
//   Racing     nobody close ahead: drive the racing line.
//   Following  a car is close ahead and there is nowhere safe to pass:
//              stay on the line and hold a gap behind it.
//   Passing    drive a line parallel to the racing line, far enough to one
//              side to clear the other car, until it is safely behind.
//
// A pass only starts on a fast part of the track (a straight), only on a side
// where the car fits between the other car and the wall, and only if the
// straight is long enough to finish the pass at the current closing speed. The follower
// does the actual steering, so this file is only about deciding the sideways
// offset and the speed limit.
//
// The other car's position comes in from outside. In the simulator that is
// its odometry. On a real car it would have to come from a detector, which
// this package does not have.
//
// Free of ROS so it can be unit tested on its own.
#ifndef F1TENTH_OVERTAKE__OVERTAKE_PLANNER_HPP_
#define F1TENTH_OVERTAKE__OVERTAKE_PLANNER_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "f1tenth_raceline/raceline_tracker.hpp"

namespace f1tenth_overtake
{

// One point of the line plus the distance to the wall on each side of it.
struct TrackPoint
{
  f1tenth_raceline::LinePoint point;
  double room_left{0.0};
  double room_right{0.0};
};

// Reads "x,y,speed,room_left,room_right" rows. A header line is skipped.
inline std::vector<TrackPoint> parse_track(std::istream & input)
{
  std::vector<TrackPoint> track;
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
    double values[5];
    int count = 0;
    bool numeric = true;
    while (count < 5 && std::getline(cells, cell, ',')) {
      try {
        values[count] = std::stod(cell);
        ++count;
      } catch (const std::exception &) {
        numeric = false;
        break;
      }
    }
    if (!numeric && track.empty()) {
      continue;  // header
    }
    if (!numeric || count != 5) {
      throw std::runtime_error(
              "track line: expected x,y,speed,room_left,room_right, got '" + row + "'");
    }
    track.push_back({{values[0], values[1], values[2]}, values[3], values[4]});
  }
  return track;
}

inline std::vector<TrackPoint> load_track(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("track line: cannot open '" + path + "'");
  }
  auto track = parse_track(file);
  if (track.size() < 3) {
    throw std::runtime_error("track line: '" + path + "' has fewer than 3 points");
  }
  return track;
}

enum class Mode {Racing, Following, Passing};

inline const char * to_string(Mode mode)
{
  switch (mode) {
    case Mode::Racing: return "racing";
    case Mode::Following: return "following";
    case Mode::Passing: return "passing";
  }
  return "?";
}

struct OvertakeConfig
{
  double detect_distance{15.0};   // m: react to a car this close ahead
  double follow_gap{2.5};         // m: gap held behind a car that cannot be passed
  double follow_gain{1.0};        // 1/s: how hard the gap is corrected
  double side_gap{0.55};          // m: sideways distance between the two cars' centres in a pass
  double wall_margin{0.45};       // m: closest the ego's centre may be to a wall in a pass
  double clear_ahead{3.0};        // m: how far ahead the ego must be before moving back
  double off_track_distance{5.0}; // m: a car further than this from the line is ignored
  // Fraction of the line's top speed: a pass may only start where the racing
  // line's own speed is at least this, i.e. on a straight.
  double pass_start_speed{0.95};
  double min_closing_speed{1.0};  // m/s: do not try to pass a car that is barely slower
  double straight_safety{1.2};    // the straight must be this many times the distance needed
  double offset_rate{0.6};        // m/s: how fast the sideways offset may change
  double pass_speed_scale{1.0};   // multiplies the line's speed while passing
};

struct Decision
{
  f1tenth_raceline::Command command;
  Mode mode{Mode::Racing};
  double offset{0.0};        // m, current sideways offset from the racing line (left +)
  double gap{0.0};           // m along the track to the other car (+ = it is ahead)
  double other_lateral{0.0}; // m, the other car's position across the track (left +)
};

class OvertakePlanner
{
public:
  OvertakePlanner(
    OvertakeConfig config, f1tenth_raceline::TrackerConfig tracker_config,
    const std::vector<TrackPoint> & track)
  : config_(config), tracker_(tracker_config, points_of(track))
  {
    top_speed_ = 0.0;
    for (const auto & t : track) {
      room_left_.push_back(t.room_left);
      room_right_.push_back(t.room_right);
      top_speed_ = std::max(top_speed_, t.point.speed);
    }
  }

  Mode mode() const {return mode_;}
  const f1tenth_raceline::RacelineTracker & tracker() const {return tracker_;}

  // Signed distance along the track from the ego to the other car, in
  // (-length/2, length/2]. Positive means the other car is ahead.
  double gap_between(std::size_t ego_index, std::size_t other_index) const
  {
    const double length = tracker_.length();
    double gap = tracker_.arc_length(other_index) - tracker_.arc_length(ego_index);
    if (gap > 0.5 * length) {
      gap -= length;
    } else if (gap <= -0.5 * length) {
      gap += length;
    }
    return gap;
  }

  // Metres of track ahead of point `index` on which the racing line stays fast
  // enough to count as a straight (see pass_start_speed).
  double straight_ahead(std::size_t index) const
  {
    const auto & line = tracker_.line();
    const double threshold = config_.pass_start_speed * top_speed_;
    double distance = 0.0;
    for (std::size_t step = 0; step < line.size(); ++step) {
      const std::size_t i = (index + step) % line.size();
      if (line[i].speed < threshold) {
        break;
      }
      const std::size_t next = (i + 1) % line.size();
      distance += std::hypot(line[next].x - line[i].x, line[next].y - line[i].y);
    }
    return distance;
  }

  // Metres of track the ego will cover while getting from `gap` behind the
  // other car to clear_ahead in front of it, and then moving back onto the
  // racing line.
  double distance_to_pass(double gap, double ego_speed, double other_speed) const
  {
    const double closing = ego_speed - other_speed;
    if (closing < config_.min_closing_speed) {
      return std::numeric_limits<double>::infinity();
    }
    const double time_to_clear = (gap + config_.clear_ahead) / closing;
    const double time_to_return = config_.side_gap / config_.offset_rate;
    return ego_speed * (time_to_clear + time_to_return);
  }

  // The sideways offset that would pass a car sitting `other_lateral` across
  // the track at point `index`. Returns false if it fits on neither side.
  bool passing_offset(std::size_t index, double other_lateral, double & offset) const
  {
    const double left_limit = room_left_[index] - config_.wall_margin;
    const double right_limit = -(room_right_[index] - config_.wall_margin);
    const double left = other_lateral + config_.side_gap;
    const double right = other_lateral - config_.side_gap;
    const double left_slack = left_limit - left;     // >= 0 means it fits
    const double right_slack = right - right_limit;
    if (left_slack < 0.0 && right_slack < 0.0) {
      return false;
    }
    offset = left_slack >= right_slack ? left : right;
    return true;
  }

  // Ego pose and speed, the other car's position and speed, and the time
  // since the last update.
  Decision update(
    double x, double y, double yaw, double speed,
    double other_x, double other_y, double other_speed, double dt)
  {
    Decision decision;
    const std::size_t ego_index = tracker_.nearest_index(x, y);
    const std::size_t other_index = tracker_.nearest_index(other_x, other_y);
    decision.gap = gap_between(ego_index, other_index);
    decision.other_lateral = tracker_.lateral_offset(other_index, other_x, other_y);

    // A car that is nowhere near the track (or no car at all) is not racing us.
    const auto & nearest_to_other = tracker_.line()[other_index];
    const bool on_track = std::hypot(
      other_x - nearest_to_other.x, other_y - nearest_to_other.y) < config_.off_track_distance;
    // Once it has our attention it keeps it for an extra 3 m, so the mode
    // does not flicker at the edge of detection.
    const double reach = config_.detect_distance + (mode_ == Mode::Racing ? 0.0 : 3.0);
    const bool ahead_close = on_track && decision.gap > 0.0 && decision.gap < reach;
    double wanted = 0.0;
    const bool fits = passing_offset(other_index, decision.other_lateral, wanted);
    const double line_speed = tracker_.line()[ego_index].speed;
    const bool on_straight = line_speed >= config_.pass_start_speed * top_speed_;
    // Enough straight left to finish? Uses the speed the ego will be doing on
    // the straight (the line's), not what it is doing now behind the other car.
    const bool room_to_finish = on_straight &&
      config_.straight_safety * distance_to_pass(decision.gap, line_speed, other_speed) <=
      straight_ahead(ego_index);

    switch (mode_) {
      case Mode::Racing:
      case Mode::Following:
        if (!ahead_close) {
          mode_ = Mode::Racing;
        } else if (fits && room_to_finish) {
          mode_ = Mode::Passing;
          target_offset_ = wanted;
        } else {
          mode_ = Mode::Following;
        }
        break;
      case Mode::Passing:
        if (!on_track || decision.gap < -config_.clear_ahead || decision.gap > reach) {
          mode_ = Mode::Racing;   // it is safely behind (or got away)
        } else if (decision.gap > config_.follow_gap && (!fits || !on_straight)) {
          // The room or the straight ran out before we were alongside: back off.
          mode_ = Mode::Following;
        } else if (fits && wanted * target_offset_ > 0.0) {
          target_offset_ = wanted;  // same side, track the other car's position
        }
        break;
    }
    if (mode_ != Mode::Passing) {
      target_offset_ = 0.0;
    }

    // Never ask for a line outside the track where the ego is now.
    const double left_limit = std::max(0.0, room_left_[ego_index] - config_.wall_margin);
    const double right_limit = -std::max(0.0, room_right_[ego_index] - config_.wall_margin);
    const double target = std::clamp(target_offset_, right_limit, left_limit);
    const double step = config_.offset_rate * std::max(dt, 0.0);
    offset_ += std::clamp(target - offset_, -step, step);

    decision.command = tracker_.update(x, y, yaw, speed, offset_);
    if (mode_ == Mode::Following) {
      // Hold the gap: match its speed, faster if the gap is long, slower if short.
      const double limit =
        other_speed + config_.follow_gain * (decision.gap - config_.follow_gap);
      decision.command.speed = std::clamp(limit, 0.0, decision.command.speed);
    } else if (mode_ == Mode::Passing) {
      decision.command.speed *= config_.pass_speed_scale;
    }
    decision.mode = mode_;
    decision.offset = offset_;
    return decision;
  }

private:
  static std::vector<f1tenth_raceline::LinePoint> points_of(const std::vector<TrackPoint> & track)
  {
    std::vector<f1tenth_raceline::LinePoint> points;
    points.reserve(track.size());
    for (const auto & t : track) {
      points.push_back(t.point);
    }
    return points;
  }

  OvertakeConfig config_;
  f1tenth_raceline::RacelineTracker tracker_;
  std::vector<double> room_left_;
  std::vector<double> room_right_;
  double top_speed_{0.0};
  Mode mode_{Mode::Racing};
  double target_offset_{0.0};
  double offset_{0.0};
};

}  // namespace f1tenth_overtake

#endif  // F1TENTH_OVERTAKE__OVERTAKE_PLANNER_HPP_
