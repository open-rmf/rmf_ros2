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

#include "Node.hpp"

#include <rmf_fleet_adapter/StandardNames.hpp>
#include <rmf_traffic_ros2/StandardNames.hpp>

namespace rmf_fleet_adapter {
namespace lift_supervisor {

// How long a session that a lift already had when we started is kept, so that
// its owner can ask for the lift again.
const auto RecoveryPeriod = std::chrono::seconds(5);

//==============================================================================
Node::Node()
: rclcpp::Node("rmf_lift_supervisor")
{
  const auto default_qos = rclcpp::SystemDefaultsQoS().keep_last(10);
  const auto transient_qos = rclcpp::SystemDefaultsQoS()
    .reliable().keep_last(100).transient_local();

  _lift_request_pub = create_publisher<LiftRequest>(
    FinalLiftRequestTopicName, transient_qos);

  // This is volatile because otherwise, after a restart, we would also receive
  // the requests of rides that are over. Fleet adapters repeat their requests.
  _adapter_lift_request_sub = create_subscription<LiftRequest>(
    AdapterLiftRequestTopicName,
    rclcpp::SystemDefaultsQoS().reliable().keep_last(100).durability_volatile(),
    [&](LiftRequest::UniquePtr msg)
    {
      _adapter_lift_request_update(std::move(msg));
    });

  _lift_state_sub = create_subscription<LiftState>(
    LiftStateTopicName, default_qos,
    [&](LiftState::UniquePtr msg)
    {
      _lift_state_update(std::move(msg));
    });
}

//==============================================================================
void Node::_adapter_lift_request_update(LiftRequest::UniquePtr msg)
{
  auto& curr_request = _active_sessions.insert(
    std::make_pair(msg->lift_name, nullptr)).first->second;

  const auto recovery_it = _recoveries.find(msg->lift_name);
  if (recovery_it == _recoveries.end())
  {
    // We do not know yet if somebody is using the lift, so keep the first
    // request until the first lift state.
    if (msg->request_type != LiftRequest::REQUEST_END_SESSION)
    {
      if (!curr_request || curr_request->session_id == msg->session_id)
        curr_request = std::move(msg);
    }
    else if (curr_request && curr_request->session_id == msg->session_id)
      curr_request = nullptr;

    return;
  }

  auto& recovering_session = recovery_it->second.session_id;
  if (!recovering_session.empty() && recovering_session != msg->session_id)
    return;

  // Either there is nothing to recover or this is the owner of the session
  recovering_session.clear();

  if (curr_request)
  {
    if (curr_request->session_id == msg->session_id)
    {
      if (msg->request_type != LiftRequest::REQUEST_END_SESSION)
      {
        // Set the timestamp to be the same so it doesn't confuse the comparison.
        msg->request_time = curr_request->request_time;
        if (*curr_request != *msg)
        {
          RCLCPP_INFO(
            this->get_logger(),
            "[%s] Received updated adapter lift request to [%s] with request type [%d]",
            msg->session_id.c_str(), msg->destination_floor.c_str(), msg->request_type
          );
        }
        curr_request = std::move(msg);
        curr_request->request_time = this->now();
        _lift_request_pub->publish(*curr_request);
      }
      else
      {
        msg->request_time = this->now();
        _lift_request_pub->publish(*msg);
        RCLCPP_INFO(
          this->get_logger(),
          "[%s] Published end lift session from lift supervisor",
          msg->session_id.c_str()
        );
        curr_request = nullptr;
      }
    }
  }
  else
  {
    if (msg->request_type != LiftRequest::REQUEST_END_SESSION)
    {
      RCLCPP_INFO(
        this->get_logger(),
        "[%s] Received new adapter lift request to [%s] with request type [%d]",
        msg->session_id.c_str(), msg->destination_floor.c_str(), msg->request_type
      );
      curr_request = std::move(msg);
      curr_request->request_time = this->now();
      _lift_request_pub->publish(*curr_request);
    }
  }

  // TODO(MXG): Make this more intelligent by scheduling the lift
}

//==============================================================================
void Node::_lift_state_update(LiftState::UniquePtr state)
{
  auto& lift_request = _active_sessions.insert(
    std::make_pair(state->lift_name, nullptr)).first->second;

  // If the lift has a session when we first hear from it, we may have been
  // restarted while a robot is using it.
  const auto now = std::chrono::steady_clock::now();
  auto& recovery = _recoveries.insert(
    {state->lift_name, {state->session_id, now + RecoveryPeriod}})
    .first->second;
  if (recovery.session_id != state->session_id || recovery.end <= now)
    recovery.session_id.clear();

  if (!recovery.session_id.empty())
  {
    // Wait for the owner of the session
    lift_request = nullptr;
    return;
  }

  if (lift_request)
  {
    const bool correct_floor = lift_request->destination_floor == state->destination_floor
      || (lift_request->destination_floor == state->current_floor && state->destination_floor.empty());

    if (!correct_floor ||
      (lift_request->door_state != state->door_state) ||
      (lift_request->session_id != state->session_id))
    {
      lift_request->request_time = this->now();
      _lift_request_pub->publish(*lift_request);
    }
  }
  else if (!state->session_id.empty())
  {
    // If the lift state has an active session but there are not supposed to be
    // any active sessions going on, we keep publishing session end requests to
    // ensure that the lift gets released
    LiftRequest request;
    request.lift_name = state->lift_name;
    request.destination_floor = state->current_floor;
    request.session_id = state->session_id;
    request.request_time = this->now();
    request.request_type = LiftRequest::REQUEST_END_SESSION;
    _lift_request_pub->publish(request);
  }
}

} // namespace lift_supervisor
} // namespace rmf_fleet_adapter
