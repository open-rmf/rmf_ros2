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

#include "../src/mutex_group_supervisor/Node.hpp"

#include <rmf_utils/catch.hpp>

namespace {

using rmf_fleet_adapter::mutex_group_supervisor::Node;
using MutexGroupRequest = rmf_fleet_msgs::msg::MutexGroupRequest;

MutexGroupRequest make_request(
  const std::string& group,
  uint64_t claimant,
  int32_t claim_sec,
  uint32_t mode)
{
  MutexGroupRequest request;
  request.group = group;
  request.claimant = claimant;
  request.claim_time.sec = claim_sec;
  request.claim_time.nanosec = 0;
  request.mode = mode;
  return request;
}

} // anonymous namespace

//==============================================================================
SCENARIO("Releasing a mutex group only re-assigns it when the holder leaves")
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  auto node = std::make_shared<Node>(rclcpp::NodeOptions().context(context));

  const std::string group = "corridor";
  const uint64_t A = 1;
  const uint64_t B = 2;
  const uint64_t C = 3;
  const auto lock = MutexGroupRequest::MODE_LOCK;
  const auto release = MutexGroupRequest::MODE_RELEASE;

  // A locks the group while it is free, then B and C wait for it. B's claim
  // is older than A's, but a waiting claimant does not take the group from
  // its holder.
  node->handle_request(make_request(group, A, 105, lock));
  REQUIRE(node->current_claimant(group) == A);

  node->handle_request(make_request(group, B, 100, lock));
  node->handle_request(make_request(group, C, 110, lock));
  REQUIRE(node->current_claimant(group) == A);

  WHEN("A waiting claimant with a later claim than the holder releases")
  {
    node->handle_request(make_request(group, C, 110, release));

    THEN("The holder keeps the group")
    {
      CHECK(node->current_claimant(group) == A);
    }
  }

  WHEN("A waiting claimant with an earlier claim than the holder releases")
  {
    node->handle_request(make_request(group, B, 100, release));

    THEN("The holder keeps the group")
    {
      CHECK(node->current_claimant(group) == A);
    }
  }

  WHEN("The holder releases")
  {
    node->handle_request(make_request(group, A, 105, release));

    THEN("The waiting claimant with the earliest claim gets the group")
    {
      CHECK(node->current_claimant(group) == B);
    }

    AND_WHEN("Every remaining claimant releases")
    {
      node->handle_request(make_request(group, C, 110, release));
      CHECK(node->current_claimant(group) == B);

      node->handle_request(make_request(group, B, 100, release));

      THEN("The group is unclaimed")
      {
        CHECK(node->current_claimant(group) == rmf_fleet_adapter::Unclaimed);
      }
    }
  }

  node.reset();
  context->shutdown("test finished");
}
