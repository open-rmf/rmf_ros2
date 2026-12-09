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

#include <rmf_utils/catch.hpp>

#include <rmf_traffic_ros2/Route.hpp>

#include <rmf_traffic/Trajectory.hpp>

SCENARIO("Route dependencies survive conversion to and from messages")
{
  using namespace std::chrono_literals;
  const auto now = std::chrono::steady_clock::now();

  rmf_traffic::Trajectory trajectory;
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  trajectory.insert(now, Eigen::Vector3d(0.0, 0.0, 0.0), zero);
  trajectory.insert(now + 10s, Eigen::Vector3d(5.0, 0.0, 0.0), zero);
  trajectory.insert(now + 20s, Eigen::Vector3d(10.0, 0.0, 0.0), zero);

  // Checkpoint 2 of this route waits for checkpoint 7 of route 1 in plan 4 of
  // participant 3.
  rmf_traffic::Route route{"L1", trajectory};
  route.add_dependency(2, rmf_traffic::Dependency{3, 4, 1, 7});

  const auto* original = route.check_dependencies(3, 4, 1);
  REQUIRE(original);
  REQUIRE(original->size() == 1);
  // DependsOnCheckpoint maps the other participant's checkpoint to the
  // checkpoint of this route that waits for it.
  CHECK(original->begin()->first == 7);
  CHECK(original->begin()->second == 2);

  WHEN("The route is converted to a message")
  {
    const auto msg = rmf_traffic_ros2::convert(route);
    REQUIRE(msg.dependencies.size() == 1);
    const auto& dep = msg.dependencies.front();
    CHECK(dep.dependent_checkpoint == 2);
    CHECK(dep.on_participant == 3);
    CHECK(dep.on_plan == 4);
    CHECK(dep.on_route == 1);
    CHECK(dep.on_checkpoint == 7);

    THEN("Converting it back gives the original dependency")
    {
      const auto round_trip = rmf_traffic_ros2::convert(msg);
      const auto* deps = round_trip.check_dependencies(3, 4, 1);
      REQUIRE(deps);
      CHECK(*deps == *original);
    }
  }
}
