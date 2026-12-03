/*
 * Copyright (C) 2019 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/

#include "make_trajectory.hpp"

#include <rmf_traffic_ros2/Time.hpp>
#include <rmf_traffic/agv/Interpolate.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

//==============================================================================
rmf_traffic::Trajectory make_trajectory(
  const rmf_fleet_msgs::msg::RobotState& state,
  const rmf_traffic::agv::VehicleTraits& traits,
  bool& is_sitting)
{
  // TODO(MXG): Account for the multi-floor use case
  std::string map_name = state.location.level_name;
  if (map_name.empty())
    map_name = "B1";


  std::vector<Eigen::Vector3d> positions;
  positions.push_back({state.location.x, state.location.y, state.location.yaw});
  for (const auto& location : state.path)
    positions.push_back({location.x, location.y, location.yaw});

  const auto start_time = rmf_traffic_ros2::convert(state.location.t);

  auto trajectory = rmf_traffic::agv::Interpolate::positions(
    traits, start_time, positions);

  if (trajectory.size() < 2)
  {
    // If a robot state results in a single-point trajectory, then we should
    // make a temporary sitting trajectory.
    const Eigen::Vector3d p = positions.front();
    rmf_traffic::Trajectory sitting;
    sitting.insert(start_time, p, Eigen::Vector3d::Zero());

    const auto finish_time = start_time + std::chrono::seconds(10);
    sitting.insert(finish_time, p, Eigen::Vector3d::Zero());

    is_sitting = true;
    return sitting;
  }

  is_sitting = false;

  return trajectory;
}

//==============================================================================
namespace {
//==============================================================================
/// Distance along a polyline of the point on it that is closest to p, looking
/// only between min_s and max_s along it. If several points are as close, the
/// first one wins, or the last one if from_end is true.
double distance_along(
  const std::vector<Eigen::Vector2d>& line,
  const std::vector<double>& s,
  const Eigen::Vector2d& p,
  double min_s,
  double max_s,
  bool from_end = false)
{
  double best_dist = std::numeric_limits<double>::infinity();
  double best_s = min_s;
  const std::size_t n = line.size() - 1;
  for (std::size_t k = 0; k < n; ++k)
  {
    const std::size_t i = from_end ? n - 1 - k : k;
    if (s[i+1] < min_s || max_s < s[i])
      continue;

    const Eigen::Vector2d d = line[i+1] - line[i];
    const double length = s[i+1] - s[i];
    double u = 0.0;
    if (length > 1e-8)
      u = (p - line[i]).dot(d) / (length * length);

    const double s_i = std::clamp(
      s[i] + u * length, std::max(min_s, s[i]), std::min(max_s, s[i+1]));
    const Eigen::Vector2d q = length > 1e-8 ?
      Eigen::Vector2d(line[i] + (s_i - s[i]) / length * d) : line[i];

    const double dist = (p - q).norm();
    if (dist < best_dist - 1e-9)
    {
      best_dist = dist;
      best_s = s_i;
    }
  }

  return best_s;
}

//==============================================================================
/// Where the straight stretch of a polyline that ends at end_s starts. It ends
/// where the line turns, including a turn in place.
double straight_start(
  const std::vector<Eigen::Vector2d>& line,
  const std::vector<double>& s,
  double end_s)
{
  // The last segment that has a length and starts before end_s. A path point
  // can be a hair off its waypoint (handle_delay keeps the trajectory if the
  // path moved by up to 1e-8), so end_s can fall just past a turn; leave a
  // margin so that the segment after the turn is not picked.
  std::size_t i = line.size() - 1;
  while (i > 0 && (s[i-1] >= end_s - 1e-6 || s[i] - s[i-1] < 1e-8))
    --i;

  if (i == 0)
    return 0.0;

  const Eigen::Vector2d d = (line[i] - line[i-1]).normalized();
  --i;
  while (i > 0)
  {
    const Eigen::Vector2d e = line[i] - line[i-1];
    const double length = s[i] - s[i-1];
    if (length < 1e-8 || std::abs(d.x()*e.y() - d.y()*e.x()) > 1e-6 * length
      || d.dot(e) <= 0.0)
    {
      break;
    }

    --i;
  }

  return s[i];
}
} // anonymous namespace

//==============================================================================
std::optional<std::size_t> reached_checkpoint(
  const rmf_traffic::Trajectory& trajectory,
  const rmf_fleet_msgs::msg::RobotState& state)
{
  if (trajectory.size() < 2)
    return std::nullopt;

  // The trajectory as a polyline, and how far along it each waypoint is
  std::vector<Eigen::Vector2d> line;
  std::vector<double> s;
  line.reserve(trajectory.size());
  s.reserve(trajectory.size());
  for (const auto& wp : trajectory)
  {
    const Eigen::Vector2d p = wp.position().head<2>();
    s.push_back(line.empty() ? 0.0 : s.back() + (p - line.back()).norm());
    line.push_back(p);
  }

  // Find how far along the trajectory the next path point that the robot has
  // to visit is. The path is the end of the path that the trajectory was made
  // from, so its last point is where the trajectory ends. A route can loop or
  // cross itself and pass a place more than once, so match the path from its
  // end: each point is the last place that is closest to it before the point
  // after it.
  double next_s = s.back();
  for (std::size_t k = state.path.size(); k > 1; --k)
  {
    const auto& l = state.path[k-2];
    next_s = distance_along(line, s, {l.x, l.y}, 0.0, next_s, true);
  }

  // The robot is on the straight stretch of the trajectory that leads to that
  // point, and has not reached the point yet.
  constexpr double tolerance = 1e-3;
  const double min_s = straight_start(line, s, next_s);
  const double max_s = state.path.empty() ?
    std::numeric_limits<double>::infinity() : next_s - tolerance;

  const auto& l = state.location;
  const double robot_s = distance_along(
    line, s, {l.x, l.y}, min_s, std::max(min_s, std::min(max_s, s.back())));

  // The last waypoint that the robot has passed
  std::size_t c = 0;
  while (c + 1 < s.size() && s[c+1] <= robot_s + tolerance && s[c+1] < max_s)
    ++c;

  // If the robot has not moved on from that waypoint, it may still be turning
  // there, so go back to where it arrived at it.
  if (robot_s < s[c] + tolerance)
  {
    while (c > 0 && s[c] - s[c-1] < tolerance)
      --c;
  }

  return c;
}

//==============================================================================
rmf_traffic::Trajectory make_trajectory(
  const rmf_traffic::Time start_time,
  const std::vector<rmf_fleet_msgs::msg::Location>& path,
  const rmf_traffic::agv::VehicleTraits& traits)
{
  std::vector<Eigen::Vector3d> positions;
  for (const auto& location : path)
    positions.push_back({location.x, location.y, location.yaw});

  return rmf_traffic::agv::Interpolate::positions(
    traits, start_time, positions);
}

//==============================================================================
rmf_traffic::Trajectory make_timed_trajectory(
  const std::vector<rmf_fleet_msgs::msg::Location>& path,
  const rmf_traffic::agv::VehicleTraits& traits)
{
  rmf_traffic::Trajectory output;
  for (const auto& location : path)
  {
    if (output.size() == 0)
    {
      output.insert(
        rmf_traffic_ros2::convert(location.t),
        Eigen::Vector3d(location.x, location.y, location.yaw),
        Eigen::Vector3d::Zero());
      continue;
    }

    std::vector<Eigen::Vector3d> positions;
    positions.reserve(2);
    positions.push_back(output.back().position());
    positions.push_back({location.x, location.y, location.yaw});

    rmf_traffic::Trajectory extension =
      rmf_traffic::agv::Interpolate::positions(traits,
        output.back().time(), positions);

    for (const auto& wp : extension)
      output.insert(wp);

    const auto wait_time = rmf_traffic_ros2::convert(location.t);
    const auto wait_duration = wait_time - output.back().time();

    if (wait_duration > std::chrono::milliseconds(1))
    {
      output.insert(
        wait_time, output.back().position(), Eigen::Vector3d::Zero());
    }
  }

  return output;
}

//==============================================================================
rmf_traffic::Route make_route(
  const rmf_fleet_msgs::msg::RobotState& state,
  const rmf_traffic::agv::VehicleTraits& traits,
  bool& is_sitting)
{
  return rmf_traffic::Route{
    state.location.level_name,
    make_trajectory(state, traits, is_sitting)
  };
}

//==============================================================================
rmf_traffic::Trajectory make_hold(
  const rmf_fleet_msgs::msg::Location& l,
  const rmf_traffic::Time t,
  rmf_traffic::Duration duration)
{
  rmf_traffic::Trajectory hold;
  const Eigen::Vector3d p{l.x, l.y, l.yaw};
  const Eigen::Vector3d v = Eigen::Vector3d::Zero();

  const auto start = t;
  const auto finish = start + duration;

  hold.insert(start, p, v);
  hold.insert(finish, p, v);

  return hold;
}
