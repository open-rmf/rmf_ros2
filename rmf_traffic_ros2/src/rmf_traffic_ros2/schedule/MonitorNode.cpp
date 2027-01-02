/*
 * Copyright (C) 2021 Open Source Robotics Foundation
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

#include "internal_MonitorNode.hpp"

#include "internal_Node.hpp"

#include <rmf_traffic_ros2/StandardNames.hpp>
#include <rmf_traffic_ros2/schedule/Query.hpp>

#include <rclcpp/event_handler.hpp>
#include <rclcpp/executors.hpp>

namespace rmf_traffic_ros2 {
namespace schedule {

//==============================================================================
MonitorNode::MonitorNode(
  std::function<void(std::shared_ptr<rclcpp::Node>)> callback,
  const rclcpp::NodeOptions& options,
  NoAutomaticSetup)
: Node("rmf_traffic_schedule_monitor", options),
  heartbeat_qos_profile(1),
  on_fail_over_callback(callback)
{
}

//==============================================================================
MonitorNode::MonitorNode(
  std::function<void(std::shared_ptr<rclcpp::Node>)> callback,
  const rclcpp::NodeOptions& options)
: MonitorNode(callback, options, no_automatic_setup)
{
  setup();
}

//==============================================================================
void MonitorNode::setup()
{
  // Period, in milliseconds, for listening for a heartbeat signal from the
  // primary node in the redundant pair
  declare_parameter<int>("heartbeat_period", 10000);
  heartbeat_period = std::chrono::milliseconds(
    get_parameter("heartbeat_period").as_int());

  start_heartbeat_listener();
  start_data_synchronisers();
}

//==============================================================================
void MonitorNode::start_heartbeat_listener()
{
  heartbeat_qos_profile
  .liveliness(RMW_QOS_POLICY_LIVELINESS_AUTOMATIC)
  .liveliness_lease_duration(heartbeat_period);

  heartbeat_sub_options.event_callbacks.liveliness_callback =
    [this](rclcpp::QOSLivelinessChangedInfo& event) -> void
    {
      RCLCPP_INFO(
        get_logger(),
        "Liveliness changed event:");
      RCLCPP_INFO(
        get_logger(),
        "  alive_count: %d",
        event.alive_count);
      RCLCPP_INFO(
        get_logger(),
        "  not_alive_count: %d",
        event.not_alive_count);
      RCLCPP_INFO(
        get_logger(),
        "  alive_count_change: %d",
        event.alive_count_change);
      RCLCPP_INFO(
        get_logger(),
        "  not_alive_count_change: %d",
        event.not_alive_count_change);
      if ( // The ideal pattern is 0, -1, 1, 1
        event.alive_count == 0 && event.alive_count_change < 0 &&
        event.not_alive_count > 0 && event.not_alive_count_change > 0)
      {
        fail_over();
      }
    };
  const auto heartbeat_callback =
    [this](const typename Heartbeat::SharedPtr msg) -> void
    {
      (void) msg;
      last_heartbeat = std::chrono::steady_clock::now();
      RCLCPP_DEBUG(
        get_logger(),
        "Received heartbeat from primary schedule node");
    };

  try
  {
    heartbeat_sub = create_subscription<Heartbeat>(
      rmf_traffic_ros2::HeartbeatTopicName,
      heartbeat_qos_profile,
      heartbeat_callback,
      heartbeat_sub_options);
  }
  catch (const rclcpp::UnsupportedEventTypeException& e)
  {
    // Some RMW implementations (e.g. rmw_zenoh_cpp) do not support
    // liveliness events. Fall back to watching the heartbeat messages
    // themselves instead of crashing during startup.
    RCLCPP_WARN(
      get_logger(),
      "Liveliness events are not supported by this RMW implementation "
      "(%s). Falling back to heartbeat message timeout for failover.",
      e.what());
    heartbeat_sub_options.event_callbacks =
      rclcpp::SubscriptionEventCallbacks();
    heartbeat_sub = create_subscription<Heartbeat>(
      rmf_traffic_ros2::HeartbeatTopicName,
      heartbeat_qos_profile,
      heartbeat_callback,
      heartbeat_sub_options);
    auto check_interval = heartbeat_period / 2;
    if (check_interval.count() < 1)
      check_interval = std::chrono::milliseconds(1);
    heartbeat_timer = create_wall_timer(
      check_interval,
      [this]() { check_heartbeat_timeout(); });
  }
  RCLCPP_INFO(
    get_logger(),
    "Set up heartbeat listener on %s with liveliness lease duration of %lu ms",
    heartbeat_sub->get_topic_name(),
    heartbeat_period.count());
}

//==============================================================================
void MonitorNode::check_heartbeat_timeout()
{
  if (!last_heartbeat.has_value() || failed_over)
    return;

  // The primary publishes a heartbeat every heartbeat_period / 2, so
  // silence for two whole periods means several heartbeats were missed.
  const auto silence =
    std::chrono::steady_clock::now() - last_heartbeat.value();
  if (silence > 2 * heartbeat_period)
    fail_over();
}

//==============================================================================
void MonitorNode::fail_over()
{
  if (failed_over)
    return;

  if (!mirror.has_value())
  {
    RCLCPP_ERROR(
      get_logger(),
      "Detected death of primary schedule node, but the mirror is not "
      "ready yet, so failover cannot happen yet");
    return;
  }

  failed_over = true;
  RCLCPP_ERROR(
    get_logger(),
    "Detected death of primary schedule node");
  on_fail_over_callback(create_new_schedule_node());
}

//==============================================================================
void MonitorNode::start_data_synchronisers()
{
  queries_info_sub = create_subscription<ScheduleQueries>(
    rmf_traffic_ros2::QueriesInfoTopicName,
    rclcpp::SystemDefaultsQoS().reliable().keep_last(1).transient_local(),
    [=](const ScheduleQueries::SharedPtr msg)
    {
      RCLCPP_INFO(
        get_logger(),
        "Handling new sync of %ld queries from primary node",
        msg->queries.size());
      // Delete past sync'd data
      registered_queries.clear();

      // Fill up with the new sync'd data
      for (uint64_t ii = 0; ii < msg->query_ids.size(); ++ii)
      {
        registered_queries.insert(
          {msg->query_ids[ii], rmf_traffic_ros2::convert(msg->queries[ii])});
      }
    });
}

//==============================================================================
std::shared_ptr<rclcpp::Node> MonitorNode::create_new_schedule_node()
{
  auto database = std::make_shared<Database>(mirror.value().fork());
  auto node = std::make_shared<rmf_traffic_ros2::schedule::ScheduleNode>(
    database,
    registered_queries,
    rclcpp::NodeOptions());
  return node;
}

//==============================================================================
std::shared_ptr<rclcpp::Node> make_monitor_node(
  std::function<void(std::shared_ptr<rclcpp::Node>)> callback,
  const rclcpp::NodeOptions& options,
  std::chrono::seconds startup_timeout)
{
  auto node = std::make_shared<MonitorNode>(callback, options);

  auto mirror_future = rmf_traffic_ros2::schedule::make_mirror(
    node, rmf_traffic::schedule::query_all());

  using namespace std::chrono_literals;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  const auto stop_time = std::chrono::steady_clock::now() + startup_timeout;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < stop_time)
  {
    executor.spin_some();

    if (mirror_future.wait_for(0s) == std::future_status::ready)
    {
      RCLCPP_INFO(
        node->get_logger(),
        "Got mirror for monitor node");
      node->mirror = mirror_future.get();
      return node;
    }
  }

  RCLCPP_WARN(
    node->get_logger(),
    "Timeout while trying to connect to traffic schedule");
  return nullptr;
}

} // namespace schedule
} // namespace rmf_traffic_ros2
