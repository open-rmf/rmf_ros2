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

#include <events/WaitForTraffic.hpp>

#include <agv/internal_FleetUpdateHandle.hpp>
#include <agv/internal_RobotUpdateHandle.hpp>
#include <rmf_fleet_adapter/agv/test/MockAdapter.hpp>
#include <rmf_traffic/geometry/Circle.hpp>
#include <rmf_traffic_ros2/Time.hpp>

#include "../mock/MockRobotCommand.hpp"

#include <rmf_utils/catch.hpp>

#include <chrono>
#include <future>
#include <thread>

namespace rmf_fleet_adapter {
namespace events {
namespace test {

namespace {

using namespace std::chrono_literals;

const std::string test_map = "test_map";

// Two robots in one fleet: the robot under test, which waits, and another
// robot whose progress it waits for.
struct WaitFixture
{
  std::shared_ptr<rclcpp::Context> rcl_context;
  std::shared_ptr<agv::test::MockAdapter> adapter;
  std::shared_ptr<agv::FleetUpdateHandle> fleet;
  std::shared_ptr<agv::Node> node;
  rmf_traffic::agv::Graph graph;

  std::shared_ptr<agv::RobotContext> context;
  std::shared_ptr<rmf_fleet_adapter_test::MockRobotCommand> command;

  std::shared_ptr<agv::RobotContext> other_context;
  std::shared_ptr<rmf_fleet_adapter_test::MockRobotCommand> other_command;

  std::shared_ptr<WaitForTraffic::Active> active;
  std::shared_ptr<bool> finished = std::make_shared<bool>(false);

  static std::size_t node_counter;

  WaitFixture()
  {
    rcl_context = std::make_shared<rclcpp::Context>();
    rcl_context->init(0, nullptr);

    adapter = std::make_shared<agv::test::MockAdapter>(
      "test_wait_for_traffic_" + std::to_string(node_counter++),
      rclcpp::NodeOptions().context(rcl_context));

    graph.add_waypoint(test_map, {0.0, 0.0}).set_charger(true); // 0
    graph.add_waypoint(test_map, {10.0, 0.0}).set_charger(true); // 1
    graph.add_lane(0, 1);
    graph.add_lane(1, 0);

    const rmf_traffic::Profile profile{
      rmf_traffic::geometry::make_final_convex<
        rmf_traffic::geometry::Circle>(0.1)
    };

    const rmf_traffic::agv::VehicleTraits traits{
      {0.7, 0.3}, {1.0, 0.45}, profile};

    fleet = adapter->add_fleet("test_fleet", traits, graph);
    node = agv::FleetUpdateHandle::Implementation::get(*fleet).node;
    adapter->start();

    command = std::make_shared<rmf_fleet_adapter_test::MockRobotCommand>(
      node, graph);
    other_command = std::make_shared<rmf_fleet_adapter_test::MockRobotCommand>(
      node, graph);

    context = add_robot(command, "test_robot", 0, profile);
    other_context = add_robot(other_command, "other_robot", 1, profile);
  }

  std::shared_ptr<agv::RobotContext> add_robot(
    const std::shared_ptr<rmf_fleet_adapter_test::MockRobotCommand>& cmd,
    const std::string& name,
    std::size_t waypoint,
    const rmf_traffic::Profile& profile)
  {
    const auto now = rmf_traffic_ros2::convert(adapter->node()->now());
    std::promise<std::shared_ptr<agv::RobotContext>> robot_added;
    fleet->add_robot(
      cmd, name, profile,
      rmf_traffic::agv::Plan::StartSet{{now, waypoint, 0.0}},
      [cmd, &robot_added](agv::RobotUpdateHandlePtr updater)
      {
        cmd->updater = updater;
        robot_added.set_value(
          agv::RobotUpdateHandle::Implementation::get(*updater)
          .context.lock());
      });

    return robot_added.get_future().get();
  }

  ~WaitFixture()
  {
    schedule_and_wait<bool>(
      [&]()
      {
        active.reset();
        return true;
      });

    std::weak_ptr<rclcpp::Node> weak_node = node;
    node->stop();
    context.reset();
    other_context.reset();
    command.reset();
    other_command.reset();
    fleet.reset();
    node.reset();
    adapter.reset();

    std::size_t wait_count = 0;
    while (const auto n = weak_node.lock())
    {
      ++wait_count;
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      if (wait_count > 200)
      {
        std::cerr << "Node is not dying during test teardown" << std::endl;
        std::terminate();
      }
    }
  }

  template<typename T>
  T schedule_and_wait(std::function<T()> job) const
  {
    std::promise<T> promise;
    auto future = promise.get_future();
    context->worker().schedule(
      [&promise, job = std::move(job)](const auto&)
      {
        promise.set_value(job());
      });

    return future.get();
  }

  // Wait until the schedule that the robot under test sees satisfies the
  // predicate. The schedule is updated on the worker, so we check it there.
  bool schedule_shows(std::function<bool()> predicate) const
  {
    const auto stop = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < stop)
    {
      if (schedule_and_wait(predicate))
        return true;
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  // Give the other robot a new plan with a route of three checkpoints, and
  // wait until the robot under test can see that plan.
  rmf_traffic::PlanId set_other_plan() const
  {
    const auto plan = schedule_and_wait<rmf_traffic::PlanId>(
      [&]()
      {
        const auto now = context->now();
        rmf_traffic::Trajectory trajectory;
        const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
        trajectory.insert(now, Eigen::Vector3d(10.0, 0.0, 0.0), zero);
        trajectory.insert(now + 10s, Eigen::Vector3d(5.0, 0.0, 0.0), zero);
        trajectory.insert(now + 20s, Eigen::Vector3d(0.0, 0.0, 0.0), zero);

        auto& itinerary = other_context->itinerary();
        const auto plan = itinerary.assign_plan_id();
        itinerary.set(plan, {rmf_traffic::Route{test_map, trajectory}});
        return plan;
      });

    const auto other = other_context->itinerary().id();
    REQUIRE(schedule_shows(
        [&]()
        {
          return context->schedule()->get_current_plan_id(other) == plan;
        }));

    return plan;
  }

  rmf_traffic::Dependency other_dependency(
    rmf_traffic::PlanId plan,
    rmf_traffic::CheckpointId checkpoint) const
  {
    return rmf_traffic::Dependency{
      other_context->itinerary().id(), plan, 0, checkpoint};
  }

  // Begin waiting for the dependencies and return how many times the robot
  // under test was told to stop while the wait began.
  std::size_t begin_waiting(const rmf_traffic::Dependencies& dependencies)
  {
    return schedule_and_wait<std::size_t>(
      [&]()
      {
        auto state = rmf_task::events::SimpleEventState::make(
          0, "test", "", rmf_task::Event::Status::Standby, {},
          context->clock());

        const auto stops_before = command->stop_count();
        active = WaitForTraffic::Active::make(
          context, context->itinerary().assign_plan_id(), dependencies,
          context->now() + 60s, state, []() {},
          [finished = finished]() { *finished = true; });

        return command->stop_count() - stops_before;
      });
  }

  bool wait_finishes() const
  {
    return schedule_shows([&]() { return *finished; });
  }
};

std::size_t WaitFixture::node_counter = 0;

} // anonymous namespace

//==============================================================================
SCENARIO_METHOD(WaitFixture, "Waiting for traffic stops the robot",
  "[WaitForTraffic]")
{
  WHEN("The robot waits for a checkpoint that the other robot has not reached")
  {
    const auto plan = set_other_plan();
    const auto stops = begin_waiting({other_dependency(plan, 2)});

    THEN("The robot is told to stop")
    {
      CHECK(stops == 1);
    }
  }

  WHEN("The plan has no dependencies")
  {
    const auto stops = begin_waiting({});

    THEN("The robot is not told to stop, and it goes")
    {
      CHECK(stops == 0);
      CHECK(wait_finishes());
    }
  }

  WHEN("The other robot has already reached the checkpoint")
  {
    const auto plan = set_other_plan();
    schedule_and_wait<bool>(
      [&]()
      {
        other_context->itinerary().reached(plan, 0, 1);
        return true;
      });

    const auto dep = other_dependency(plan, 1);
    REQUIRE(schedule_shows(
        [&]()
        {
          return context->schedule()->watch_dependency(
            dep, []() {}, []() {}).reached();
        }));

    const auto stops = begin_waiting({dep});

    THEN("The robot is not told to stop, and it goes")
    {
      CHECK(stops == 0);
      CHECK(wait_finishes());
    }
  }

  WHEN("The only dependency is on a plan that the other robot replaced")
  {
    const auto old_plan = set_other_plan();
    set_other_plan();

    const auto dep = other_dependency(old_plan, 2);
    REQUIRE(schedule_shows(
        [&]()
        {
          return context->schedule()->watch_dependency(
            dep, []() {}, []() {}).deprecated();
        }));

    const auto stops = begin_waiting({dep});

    THEN("The robot is not told to stop, and it goes")
    {
      CHECK(stops == 0);
      CHECK(wait_finishes());
    }
  }
}

} // namespace test
} // namespace events
} // namespace rmf_fleet_adapter
