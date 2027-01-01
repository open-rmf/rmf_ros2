/*
 * Copyright (C) 2027 Open Source Robotics Foundation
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

#include <rclcpp/rclcpp.hpp>

#include "../../src/rmf_traffic_ros2/schedule/internal_MonitorNode.hpp"

using namespace std::chrono_literals;
using rmf_traffic_ros2::schedule::MonitorNode;

//==============================================================================
SCENARIO("Monitor heartbeat timeout")
{
  rclcpp::init(0, nullptr);

  bool failover_called = false;
  auto node = std::make_shared<MonitorNode>(
    [&failover_called](std::shared_ptr<rclcpp::Node>)
    {
      failover_called = true;
    },
    rclcpp::NodeOptions(),
    MonitorNode::no_automatic_setup);
  node->heartbeat_period = 100ms;

  // No heartbeat received yet: the primary may simply not have started,
  // so this must not trigger a failover.
  node->check_heartbeat_timeout();
  CHECK_FALSE(failover_called);
  CHECK_FALSE(node->failed_over);

  // A fresh heartbeat must not trigger a failover either.
  node->last_heartbeat = std::chrono::steady_clock::now();
  node->check_heartbeat_timeout();
  CHECK_FALSE(failover_called);
  CHECK_FALSE(node->failed_over);

  // A stale heartbeat would trigger a failover, but the mirror is not
  // ready in this test, so it must be deferred instead of crashing on
  // the empty mirror or calling the failover callback.
  node->last_heartbeat =
    std::chrono::steady_clock::now() - 1s;
  node->check_heartbeat_timeout();
  CHECK_FALSE(failover_called);
  CHECK_FALSE(node->failed_over);

  node.reset();
  rclcpp::shutdown();
}
