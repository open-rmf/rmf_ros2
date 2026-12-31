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

#include "../../src/lift_supervisor/Node.hpp"

#include <rmf_fleet_adapter/StandardNames.hpp>
#include <rmf_utils/catch.hpp>

#include <rclcpp/executors.hpp>

namespace rmf_fleet_adapter {
namespace phases {
namespace test {

using rmf_lift_msgs::msg::LiftRequest;
using rmf_lift_msgs::msg::LiftState;
using namespace std::chrono_literals;

//==============================================================================
SCENARIO("lift supervisor restarts", "[phases][lift_supervisor]")
{
  // Shut down after the nodes below are gone, not when the program exits
  rclcpp::init(0, nullptr);
  const std::shared_ptr<void> shutdown(
    nullptr, [](void*) { rclcpp::shutdown(); });

  const auto node = std::make_shared<rclcpp::Node>("test_lift");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  // A mock lift that does what the last request tells it to do
  LiftState state;
  state.lift_name = "test_lift";
  state.available_floors = {"L1", "L2", "L3"};
  state.current_floor = "L1";
  std::vector<LiftRequest> received;
  const auto lift_sub = node->create_subscription<LiftRequest>(
    FinalLiftRequestTopicName, rclcpp::QoS(100).reliable(),
    [&](const LiftRequest& request)
    {
      received.push_back(request);
      state.current_floor = request.destination_floor;
      state.destination_floor = request.destination_floor;
      state.door_state = request.door_state;
      state.session_id =
      request.request_type == LiftRequest::REQUEST_END_SESSION ?
      "" : request.session_id;
    });

  // Fleet adapters repeat the request of each robot at every lift state
  const auto request_pub = node->create_publisher<LiftRequest>(
    AdapterLiftRequestTopicName,
    rclcpp::QoS(100).reliable().transient_local());
  const auto request = [&](
    const std::string& robot, const std::string& floor, uint8_t type)
    {
      LiftRequest msg;
      msg.lift_name = "test_lift";
      msg.request_time = node->now();
      msg.session_id = robot;
      msg.request_type = type;
      msg.destination_floor = floor;
      msg.door_state = LiftRequest::DOOR_OPEN;
      request_pub->publish(msg);
    };

  bool lift_connected = true;
  bool robot_waiting = false;
  bool robot_riding = false;
  const auto state_pub = node->create_publisher<LiftState>(
    LiftStateTopicName, 10);
  const auto state_timer = node->create_wall_timer(200ms, [&]()
      {
        if (!lift_connected)
          return;

        state.lift_time = node->now();
        state_pub->publish(state);
        if (robot_waiting)
          request("waiting", "L3", LiftRequest::REQUEST_AGV_MODE);
        if (robot_riding)
          request("riding", "L2", LiftRequest::REQUEST_AGV_MODE);
        else if (state.session_id == "riding")
          request("riding", "L2", LiftRequest::REQUEST_END_SESSION);
      });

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

  auto supervisor = std::make_shared<lift_supervisor::Node>();
  executor.add_node(supervisor);

  const auto restart_supervisor = [&]()
    {
      executor.remove_node(supervisor);
      supervisor.reset();
      received.clear();
      supervisor = std::make_shared<lift_supervisor::Node>();
      executor.add_node(supervisor);
    };

  WHEN("one robot is using the lift and another one is waiting for it")
  {
    // An earlier ride of the same robot
    wait_for_supervisor();
    request("riding", "L3", LiftRequest::REQUEST_AGV_MODE);
    request("riding", "L3", LiftRequest::REQUEST_END_SESSION);

    robot_riding = true;
    spin_until(10s, [&]() { return state.session_id == "riding"; });
    REQUIRE(state.session_id == "riding");
    robot_waiting = true;

    restart_supervisor();
    spin_until(8s, never);

    THEN("the lift stays with the robot that is using it")
    {
      for (const auto& r : received)
      {
        CHECK(r.session_id == "riding");
        CHECK(r.destination_floor == "L2");
        CHECK(r.request_type != LiftRequest::REQUEST_END_SESSION);
      }
      CHECK(state.session_id == "riding");
      CHECK(state.current_floor == "L2");

      AND_THEN("the waiting robot gets the lift afterwards")
      {
        robot_riding = false;
        spin_until(10s, [&]() { return state.session_id == "waiting"; });
        CHECK(state.session_id == "waiting");
        CHECK(state.current_floor == "L3");
      }
    }
  }

  WHEN("the lift reports a session that nobody asks for")
  {
    state.session_id = "gone";
    restart_supervisor();

    THEN("the session gets ended")
    {
      spin_until(10s, [&]() { return state.session_id.empty(); });
      CHECK(state.session_id.empty());
    }
  }

  // Requests from a person are not repeated
  WHEN("the lift is used and released right after the start")
  {
    wait_for_supervisor();
    request("person", "L2", LiftRequest::REQUEST_AGV_MODE);
    spin_until(10s, [&]() { return state.session_id == "person"; });
    REQUIRE(state.session_id == "person");
    request("person", "L2", LiftRequest::REQUEST_END_SESSION);
    spin_until(1s, [&]() { return state.session_id.empty(); });

    THEN("the next one gets the lift")
    {
      CHECK(state.session_id.empty());
      robot_waiting = true;
      spin_until(1s, [&]() { return state.session_id == "waiting"; });
      CHECK(state.session_id == "waiting");
    }
  }

  WHEN("a request arrives before the first lift state")
  {
    lift_connected = false;
    restart_supervisor();
    wait_for_supervisor();
    request("person", "L2", LiftRequest::REQUEST_AGV_MODE);
    spin_until(1s, never);
    lift_connected = true;

    THEN("it still gets the lift")
    {
      spin_until(2s, [&]() { return state.session_id == "person"; });
      CHECK(state.session_id == "person");
    }
  }
}

} // namespace test
} // namespace phases
} // namespace rmf_fleet_adapter
