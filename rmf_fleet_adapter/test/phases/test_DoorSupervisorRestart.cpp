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

#include "MockAdapterFixture.hpp"

#include "../../src/door_supervisor/Node.hpp"

#include <phases/DoorOpen.hpp>
#include <rmf_fleet_adapter/StandardNames.hpp>
#include <rmf_utils/catch.hpp>

#include <rclcpp/executors.hpp>

namespace rmf_fleet_adapter {
namespace phases {
namespace test {

using rmf_door_msgs::msg::DoorMode;
using rmf_door_msgs::msg::DoorRequest;
using rmf_door_msgs::msg::DoorState;
using namespace std::chrono_literals;

//==============================================================================
SCENARIO_METHOD(
  MockAdapterFixture,
  "door supervisor restarts",
  "[phases][door_supervisor]")
{
  // Shut down after the nodes below are gone, not when the program exits
  rclcpp::init(0, nullptr);
  const std::shared_ptr<void> shutdown(
    nullptr, [](void*) { rclcpp::shutdown(); });

  // A mock door that does what the last request tells it to do
  const auto door = std::make_shared<rclcpp::Node>("test_door");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(door);

  uint32_t mode = DoorMode::MODE_CLOSED;
  std::size_t close_requests = 0;
  const auto request_sub = door->create_subscription<DoorRequest>(
    FinalDoorRequestTopicName, 10,
    [&](const DoorRequest& request)
    {
      mode = request.requested_mode.value;
      if (mode == DoorMode::MODE_CLOSED)
        ++close_requests;
    });

  const auto state_pub = door->create_publisher<DoorState>(
    DoorStateTopicName, 10);
  const auto state_timer = door->create_wall_timer(200ms, [&]()
      {
        DoorState state;
        state.door_time = door->now();
        state.door_name = "test_door";
        state.current_mode.value = mode;
        state_pub->publish(state);
      });

  const auto request_pub = door->create_publisher<DoorRequest>(
    AdapterDoorRequestTopicName, 10);
  const auto request = [&](uint32_t requested_mode)
    {
      DoorRequest msg;
      msg.door_name = "test_door";
      msg.requester_id = "somebody_else";
      msg.request_time = door->now();
      msg.requested_mode.value = requested_mode;
      request_pub->publish(msg);
    };

  std::size_t heartbeats = 0;
  const auto heartbeat_sub =
    door->create_subscription<rmf_door_msgs::msg::SupervisorHeartbeat>(
    DoorSupervisorHeartbeatTopicName, 10,
    [&](const rmf_door_msgs::msg::SupervisorHeartbeat&) { ++heartbeats; });

  const auto spin_until =
    [&](std::chrono::seconds limit, std::function<bool()> condition)
    {
      const auto end = std::chrono::steady_clock::now() + limit;
      while (!condition() && std::chrono::steady_clock::now() < end)
        executor.spin_once(20ms);
    };
  const auto never = []() { return false; };
  const auto wait_for_supervisor = [&]()
    {
      spin_until(
        10s, [&]() { return request_pub->get_subscription_count() > 0; });
    };

  auto supervisor = std::make_shared<door_supervisor::Node>();
  executor.add_node(supervisor);

  const auto restart_supervisor = [&]()
    {
      executor.remove_node(supervisor);
      supervisor.reset();
      heartbeats = 0;
      supervisor = std::make_shared<door_supervisor::Node>();
      executor.add_node(supervisor);
    };

  WHEN("a robot is passing through the door")
  {
    const auto info = add_robot();
    const auto& context = info.context;
    // A robot without a task releases its door after 10 seconds
    info.schedule_and_wait<bool>([&]()
      {
        context->current_task_id("test_task");
        return true;
      });

    std::atomic_bool opened{false};
    const auto active_phase = std::make_shared<DoorOpen::PendingPhase>(
      context, "test_door", context->requester_id(), context->now())->begin();
    const rmf_rxcpp::subscription_guard sub =
      active_phase->observe().subscribe([&opened](const auto& status)
        {
          if (status.state == LegacyTask::StatusMsg::STATE_COMPLETED)
            opened = true;
        });
    spin_until(10s, [&]() { return opened.load(); });
    REQUIRE(opened);
    REQUIRE(mode == DoorMode::MODE_OPEN);
    close_requests = 0;

    restart_supervisor();

    THEN("the door stays open")
    {
      spin_until(10s, never);
      CHECK(close_requests == 0);
      CHECK(mode == DoorMode::MODE_OPEN);
    }
  }

  WHEN("nobody is using a door that was left open")
  {
    mode = DoorMode::MODE_OPEN;
    restart_supervisor();

    THEN("the door gets closed")
    {
      spin_until(10s, [&]() { return mode == DoorMode::MODE_CLOSED; });
      CHECK(mode == DoorMode::MODE_CLOSED);
    }
  }

  WHEN("somebody else uses an open door right after the restart")
  {
    mode = DoorMode::MODE_OPEN;
    restart_supervisor();
    spin_until(10s, [&]() { return heartbeats > 0; });
    request(DoorMode::MODE_OPEN);
    request(DoorMode::MODE_CLOSED);

    THEN("the door stays open while other robots can still ask for it")
    {
      spin_until(3s, never);
      CHECK(close_requests == 0);

      AND_THEN("it gets closed if they do not")
      {
        spin_until(10s, [&]() { return mode == DoorMode::MODE_CLOSED; });
        CHECK(mode == DoorMode::MODE_CLOSED);
      }
    }
  }

  WHEN("the door was closed at the start")
  {
    wait_for_supervisor();
    spin_until(1s, never);
    request(DoorMode::MODE_OPEN);
    spin_until(1s, [&]() { return mode == DoorMode::MODE_OPEN; });
    REQUIRE(mode == DoorMode::MODE_OPEN);
    request(DoorMode::MODE_CLOSED);

    THEN("it closes as soon as nobody needs it")
    {
      spin_until(1s, [&]() { return mode == DoorMode::MODE_CLOSED; });
      CHECK(mode == DoorMode::MODE_CLOSED);
    }
  }
}

} // namespace test
} // namespace phases
} // namespace rmf_fleet_adapter
