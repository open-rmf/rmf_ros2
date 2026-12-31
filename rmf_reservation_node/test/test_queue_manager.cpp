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

#define CATCH_CONFIG_MAIN
#include <rmf_utils/catch.hpp>

#include <rclcpp/rclcpp.hpp>

#include <rmf_fleet_adapter/StandardNames.hpp>
#include <rmf_reservation_msgs/msg/claim_request.hpp>
#include <rmf_reservation_msgs/msg/flexible_time_request.hpp>
#include <rmf_reservation_msgs/msg/release_request.hpp>
#include <rmf_reservation_msgs/msg/reservation_allocation.hpp>
#include <rmf_reservation_msgs/msg/ticket.hpp>

#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

using namespace rmf_fleet_adapter;
using namespace rmf_reservation_msgs::msg;
using namespace std::chrono_literals;

//==============================================================================
/// Runs the real queue_manager and plays the part of the fleet adapter. Both use
/// a random namespace, so that they cannot affect any other queue_manager.
class QueueManagerTest
{
public:
  QueueManagerTest()
  {
    setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
    const auto ns = "/test_" + std::to_string(std::random_device()());
    const auto ns_rule = "__ns:=" + ns;

    _queue_manager = fork();
    if (_queue_manager == 0)
    {
      // This topic has an absolute name, so the namespace does not apply to it
      const auto spot_rule = "/rmf/reservations/free_parking_spot:=" + ns
        + "/free_parking_spot";
      execl(QUEUE_MANAGER_PATH, QUEUE_MANAGER_PATH, "--ros-args",
        "-r", ns_rule.c_str(), "-r", spot_rule.c_str(), nullptr);
      _exit(127);
    }

    if (!rclcpp::ok())
      rclcpp::init(0, nullptr);

    _node = std::make_shared<rclcpp::Node>("test_queue_manager", ns);
    const auto qos = rclcpp::QoS(10).reliable().transient_local();
    _request_pub = _node->create_publisher<FlexibleTimeRequest>(
      ReservationRequestTopicName, qos);
    _claim_pub = _node->create_publisher<ClaimRequest>(
      ReservationClaimTopicName, qos);
    _release_pub = _node->create_publisher<ReleaseRequest>(
      ReservationReleaseTopicName, qos);
    _ticket_sub = _node->create_subscription<Ticket>(
      ReservationResponseTopicName, qos,
      [this](const Ticket& msg) { _tickets[msg.header.request_id] = msg; });
    _allocation_sub = _node->create_subscription<ReservationAllocation>(
      ReservationAllocationTopicName, qos,
      [this](const ReservationAllocation& msg)
      {
        _allocated[msg.ticket.ticket_id] = msg.resource;
      });
  }

  ~QueueManagerTest()
  {
    kill(_queue_manager, SIGINT);
    waitpid(_queue_manager, nullptr, 0);
  }

  /// Ask for any one of these locations, and get the ticket
  uint64_t claim(
    const std::vector<std::string>& locations,
    const std::vector<std::string>& waitpoints = {})
  {
    FlexibleTimeRequest request;
    request.header.fleet_name = "fleet";
    request.header.request_id = ++_last_request_id;
    request.header.robot_name = "robot_" + std::to_string(_last_request_id);
    for (const auto& location : locations)
    {
      request.alternatives.emplace_back();
      request.alternatives.back().resource_name = location;
    }
    _request_pub->publish(request);
    REQUIRE(wait_for([&]() { return _tickets.count(_last_request_id) > 0; }));

    ClaimRequest claim;
    claim.ticket = _tickets[_last_request_id];
    claim.wait_points = waitpoints;
    _claim_pub->publish(claim);
    return claim.ticket.ticket_id;
  }

  void release(uint64_t ticket)
  {
    ReleaseRequest msg;
    msg.ticket.ticket_id = ticket;
    _release_pub->publish(msg);
  }

  /// Wait until the ticket is given this location
  bool gets(uint64_t ticket, const std::string& location)
  {
    return wait_for([&]() { return _allocated[ticket] == location; });
  }

private:
  bool wait_for(std::function<bool()> done)
  {
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (!done() && std::chrono::steady_clock::now() < end)
    {
      rclcpp::spin_some(_node);
      std::this_thread::sleep_for(10ms);
    }
    return done();
  }

  pid_t _queue_manager;
  uint64_t _last_request_id = 0;
  std::map<uint64_t, Ticket> _tickets;
  std::map<uint64_t, std::string> _allocated;
  rclcpp::Node::SharedPtr _node;
  rclcpp::Publisher<FlexibleTimeRequest>::SharedPtr _request_pub;
  rclcpp::Publisher<ClaimRequest>::SharedPtr _claim_pub;
  rclcpp::Publisher<ReleaseRequest>::SharedPtr _release_pub;
  rclcpp::Subscription<Ticket>::SharedPtr _ticket_sub;
  rclcpp::Subscription<ReservationAllocation>::SharedPtr _allocation_sub;
};

//==============================================================================
TEST_CASE("Releasing a waiting ticket removes it from every queue")
{
  QueueManagerTest test;
  const auto in_pantry = test.claim({"pantry"});
  REQUIRE(test.gets(in_pantry, "pantry"));
  const auto in_lounge = test.claim({"lounge"});
  REQUIRE(test.gets(in_lounge, "lounge"));

  // This one is first in line for both locations, but gives up
  const auto gives_up = test.claim({"pantry", "lounge"}, {"waitpoint_1"});
  REQUIRE(test.gets(gives_up, "waitpoint_1"));
  const auto next_for_pantry = test.claim({"pantry"}, {"waitpoint_2"});
  REQUIRE(test.gets(next_for_pantry, "waitpoint_2"));
  const auto next_for_lounge = test.claim({"lounge"}, {"waitpoint_3"});
  REQUIRE(test.gets(next_for_lounge, "waitpoint_3"));
  test.release(gives_up);

  test.release(in_pantry);
  CHECK(test.gets(next_for_pantry, "pantry"));
  test.release(in_lounge);
  CHECK(test.gets(next_for_lounge, "lounge"));
}
