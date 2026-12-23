/*
 * Copyright (C) 2026 Open Source Robotics Foundation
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

#include "phases/MockAdapterFixture.hpp"

#include <agv/internal_RobotUpdateHandle.hpp>
#include <rmf_traffic/Trajectory.hpp>
#include <rmf_traffic_ros2/Time.hpp>
#include <rmf_utils/catch.hpp>

#include <chrono>

namespace rmf_fleet_adapter {
namespace phases {
namespace test {

SCENARIO_METHOD(
  MockAdapterFixture,
  "ScheduleOverride handles stationary trajectory without invalid delay",
  "[schedule_override]")
{
  using namespace std::chrono_literals;

  const auto info = add_robot("stationary_robot");
  const auto& context = info.context;
  auto nav_params = std::make_shared<agv::NavParams>();
  nav_params->skip_rotation_commands = false;
  context->set_nav_params(std::move(nav_params));

  auto run_stationary_override =
    [&](rmf_traffic::Duration start_offset, rmf_traffic::Duration end_offset)
    -> std::optional<rmf_traffic::Duration>
    {
      const auto now = rmf_traffic_ros2::convert(context->node()->now());
      rmf_traffic::Trajectory traj;
      traj.insert(now + start_offset, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
      traj.insert(now + end_offset, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});

      rmf_traffic::Route route("test_map", std::move(traj));
      const auto plan_id = context->itinerary().assign_plan_id();
      context->itinerary().set(plan_id, {route});

      agv::ScheduleOverride schedule_override{route, plan_id, {}};
      schedule_override.overridden_update(
        context, "test_map", Eigen::Vector3d(0.0, 0.0, 0.0));

      return context->itinerary().cumulative_delay(plan_id);
    };

  WHEN("now is inside the stationary waiting window")
  {
    const auto delay = run_stationary_override(-5s, 5s);
    const auto delay_s = rmf_traffic::time::to_seconds(
      delay.value_or(rmf_traffic::Duration(0)));
    THEN("the delay is finite and near zero")
    {
      CHECK(std::abs(delay_s) < 1.0);
    }
  }

  WHEN("now is before the stationary waiting window (early)")
  {
    const auto delay = run_stationary_override(10s, 20s);
    REQUIRE(delay.has_value());
    const auto delay_s = rmf_traffic::time::to_seconds(*delay);
    THEN("the delay is negative (around -10s)")
    {
      CHECK(delay_s < -8.0);
      CHECK(delay_s > -12.0);
    }
  }

  WHEN("now is after the stationary waiting window (late)")
  {
    const auto delay = run_stationary_override(-20s, -10s);
    REQUIRE(delay.has_value());
    const auto delay_s = rmf_traffic::time::to_seconds(*delay);
    THEN("the delay is positive (around +10s)")
    {
      CHECK(delay_s > 8.0);
      CHECK(delay_s < 12.0);
    }
  }
}

} // namespace test
} // namespace phases
} // namespace rmf_fleet_adapter
