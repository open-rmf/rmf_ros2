/*
 * Copyright (C) 2020 Open Source Robotics Foundation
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

#include <rclcpp/rclcpp.hpp>
#include <rmf_task_ros2/Dispatcher.hpp>

// mock Fleet Adapter to test dispatcher
#include <rmf_task_ros2/bidding/AsyncBidder.hpp>
#include <rmf_task_ros2/StandardNames.hpp>

#include <rmf_task_msgs/srv/submit_task.hpp>
#include <rmf_task_msgs/srv/cancel_task.hpp>
#include <rmf_task_msgs/srv/get_dispatch_states.hpp>

#include <rmf_task_msgs/srv/submit_task.hpp>

#include <rmf_task_msgs/msg/api_request.hpp>
#include <rmf_task_msgs/msg/api_response.hpp>

#include <nlohmann/json.hpp>

#include <chrono>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <rmf_utils/catch.hpp>

namespace rmf_task_ros2 {

//==============================================================================
SCENARIO("Dispatcher API Test", "[Dispatcher][.flaky]")
{
  rmf_task_msgs::msg::TaskDescription task_desc1;
  rmf_task_msgs::msg::TaskDescription task_desc2;
  task_desc1.task_type.type = rmf_task_msgs::msg::TaskType::TYPE_STATION;
  task_desc2.task_type.type = rmf_task_msgs::msg::TaskType::TYPE_CLEAN;

  //============================================================================
  const auto rcl_context = std::make_shared<rclcpp::Context>();
  rcl_context->init(0, nullptr);

  const auto node = std::make_shared<rclcpp::Node>(
    "test_dispatcher_node", rclcpp::NodeOptions().context(rcl_context));

  const auto dispatcher = Dispatcher::make(node);
  auto dispatcher_spin_thread = std::thread(
    [dispatcher]()
    {
      dispatcher->spin();
    });

  WHEN("Check service interfaces")
  {
    using SubmitTaskSrv = rmf_task_msgs::srv::SubmitTask;
    using CancelTaskSrv = rmf_task_msgs::srv::CancelTask;
    using GetDispatchStatesSrv = rmf_task_msgs::srv::GetDispatchStates;

    auto submit_client = dispatcher->node()->create_client<SubmitTaskSrv>(
      rmf_task_ros2::SubmitTaskSrvName);
    REQUIRE(submit_client->wait_for_service(std::chrono::milliseconds(0)));
    auto cancel_client = dispatcher->node()->create_client<CancelTaskSrv>(
      rmf_task_ros2::CancelTaskSrvName);
    REQUIRE(cancel_client->wait_for_service(std::chrono::milliseconds(0)));
    auto get_tasks_client =
      dispatcher->node()->create_client<GetDispatchStatesSrv>(
      rmf_task_ros2::GetDispatchStatesSrvName);
    REQUIRE(get_tasks_client->wait_for_service(std::chrono::milliseconds(0)));
  }

  WHEN("Add 1 and cancel task")
  {
    // add task
    const auto id = dispatcher->submit_task(task_desc1);
    REQUIRE(id.has_value());
    CHECK(dispatcher->active_dispatches().size() == 1);
    CHECK(dispatcher->finished_dispatches().size() == 0);
    const auto state = dispatcher->get_dispatch_state(*id);
    REQUIRE(state.has_value());
    REQUIRE(state->status == DispatchState::Status::Queued);

    // cancel task
    REQUIRE(dispatcher->cancel_task(*id));
    REQUIRE(dispatcher->active_dispatches().size() == 0);
    REQUIRE(dispatcher->finished_dispatches().size() == 1);

    // check nonsense id
    REQUIRE(!(dispatcher->get_dispatch_state("non_existent_id")));

    // Try sleeping for a moment here to mitigate race conditions.
    // TODO(MXG): We should rework these tests so that we don't need to put in
    // arbitrary waits, and so that we can ensure that the correct behavior is
    // happening, exactly as intended.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // add an invalid task
    task_desc2.task_type.type = 10; // this is invalid
    REQUIRE(dispatcher->submit_task(task_desc2) == std::nullopt);
  }

  //============================================================================
  // test on change fn callback
  const auto change_times = std::make_shared<int>(0);
  const auto test_id = std::make_shared<std::string>();
  dispatcher->on_change(
    [change_times, test_id](const auto& state)
    {
      *test_id = state.task_id;
      (*change_times)++;
    }
  );

  WHEN("Track Task till Bidding Failed")
  {
    // Submit first task and wait for bidding
    auto id = dispatcher->submit_task(task_desc1);
    REQUIRE(dispatcher->active_dispatches().size() == 1);
    const auto state = dispatcher->get_dispatch_state(*id);
    REQUIRE(state.has_value());
    REQUIRE(state->status == DispatchState::Status::Queued);

    // Default 2s timeout, wait 3s for timetout, should fail here
    std::this_thread::sleep_for(std::chrono::milliseconds(3500));
    CHECK(dispatcher->get_dispatch_state(*id)->status ==
      DispatchState::Status::FailedToAssign);

    CHECK(dispatcher->finished_dispatches().size() == 1);
    // TODO(MXG): Flake out after previous line: SIGABRT
    CHECK(*test_id == id);
    CHECK(*change_times == 2); // add and failed

    // Submit another task
    id = dispatcher->submit_task(task_desc2);
    REQUIRE(id.has_value());
    std::this_thread::sleep_for(std::chrono::milliseconds(3000));
    REQUIRE(dispatcher->finished_dispatches().size() == 2);
    REQUIRE(*test_id == *id);
    CHECK(*change_times == 4); // add and failed x2
  }

  //============================================================================
  // Setup Mock Fleetadapter: mock bidder to test
  auto bidder = bidding::AsyncBidder::make(
    node,
    [](const bidding::BidNoticeMsg& notice, auto respond)
    {
      const auto request = nlohmann::json::parse(notice.request);
      if (request["category"] != "patrol")
        return respond(bidding::Response{std::nullopt, {}});

      // Provide a best estimate
      bidding::Response::Proposal best_robot_estimate;
      best_robot_estimate.fleet_name = "dummy_fleet";
      best_robot_estimate.new_cost = 13.5;
      respond(bidding::Response{best_robot_estimate, {}});
    }
  );

  rclcpp::shutdown(rcl_context);
  dispatcher_spin_thread.join();
}

//==============================================================================
SCENARIO(
  "Timestamp task IDs stay unique while the clock is not advancing",
  "[Dispatcher]")
{
  using ApiRequestMsg = rmf_task_msgs::msg::ApiRequest;
  using ApiResponseMsg = rmf_task_msgs::msg::ApiResponse;

  const auto rcl_context = std::make_shared<rclcpp::Context>();
  rcl_context->init(0, nullptr);

  // With use_sim_time enabled and no /clock message, the clock of the
  // dispatcher stays at zero, so every request below gets the same timestamp.
  const auto dispatcher = Dispatcher::make(
    std::make_shared<rclcpp::Node>(
      "test_timestamp_task_id_dispatcher",
      rclcpp::NodeOptions()
      .context(rcl_context)
      .parameter_overrides(
        {
          rclcpp::Parameter("use_sim_time", true),
          rclcpp::Parameter("use_timestamp_for_task_id", true)
        })));

  auto dispatcher_spin_thread = std::thread(
    [dispatcher]()
    {
      dispatcher->spin();
    });

  const auto requester = std::make_shared<rclcpp::Node>(
    "test_timestamp_task_id_requester",
    rclcpp::NodeOptions().context(rcl_context));

  const auto qos =
    rclcpp::SystemDefaultsQoS().keep_last(10).reliable().transient_local();

  // Maps each request ID to the task ID that the dispatcher assigned to it
  std::unordered_map<std::string, std::string> task_ids;
  const auto response_sub = requester->create_subscription<ApiResponseMsg>(
    "task_api_responses", qos,
    [&task_ids](const ApiResponseMsg& msg)
    {
      const auto response = nlohmann::json::parse(msg.json_msg);
      task_ids[msg.request_id] =
        response["state"]["booking"]["id"].get<std::string>();
    });

  const auto request_pub =
    requester->create_publisher<ApiRequestMsg>("task_api_requests", qos);

  const std::size_t num_requests = 5;
  for (std::size_t i = 0; i < num_requests; ++i)
  {
    nlohmann::json request;
    request["type"] = "dispatch_task_request";
    request["request"]["category"] = "patrol";
    request["request"]["description"]["places"] = {"A", "B"};
    request["request"]["description"]["rounds"] = 1;

    request_pub->publish(
      rmf_task_msgs::build<ApiRequestMsg>()
      .json_msg(request.dump())
      .request_id("timestamp_task_id_request_" + std::to_string(i)));
  }

  rclcpp::ExecutorOptions options;
  options.context = rcl_context;
  rclcpp::executors::SingleThreadedExecutor executor(options);
  executor.add_node(requester);

  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (task_ids.size() < num_requests
    && std::chrono::steady_clock::now() < deadline)
  {
    executor.spin_once(std::chrono::milliseconds(100));
  }

  rclcpp::shutdown(rcl_context);
  dispatcher_spin_thread.join();

  REQUIRE(task_ids.size() == num_requests);

  std::unordered_set<std::string> unique_task_ids;
  for (const auto& [request_id, task_id] : task_ids)
    unique_task_ids.insert(task_id);

  CHECK(unique_task_ids.size() == num_requests);
  CHECK(dispatcher->active_dispatches().size() == num_requests);
}

//==============================================================================
SCENARIO(
  "terminated_tasks_max_size must be at least 1",
  "[Dispatcher]")
{
  const auto rcl_context = std::make_shared<rclcpp::Context>();
  rcl_context->init(0, nullptr);

  WHEN("terminated_tasks_max_size is 0")
  {
    const auto node = std::make_shared<rclcpp::Node>(
      "test_zero_terminated_tasks_dispatcher",
      rclcpp::NodeOptions()
      .context(rcl_context)
      .parameter_overrides(
        {
          rclcpp::Parameter("terminated_tasks_max_size", 0)
        }));

    CHECK_THROWS_AS(
      Dispatcher::make(node),
      rclcpp::exceptions::InvalidParameterValueException);
  }

  WHEN("terminated_tasks_max_size is negative")
  {
    const auto node = std::make_shared<rclcpp::Node>(
      "test_negative_terminated_tasks_dispatcher",
      rclcpp::NodeOptions()
      .context(rcl_context)
      .parameter_overrides(
        {
          rclcpp::Parameter("terminated_tasks_max_size", -5)
        }));

    CHECK_THROWS_AS(
      Dispatcher::make(node),
      rclcpp::exceptions::InvalidParameterValueException);
  }

  WHEN("terminated_tasks_max_size uses default descriptor")
  {
    const auto node = std::make_shared<rclcpp::Node>(
      "test_default_terminated_tasks_dispatcher",
      rclcpp::NodeOptions().context(rcl_context));

    const auto dispatcher = Dispatcher::make(node);
    const auto descriptor =
      node->describe_parameter("terminated_tasks_max_size");
    CHECK(descriptor.read_only);
    REQUIRE(descriptor.integer_range.size() == 1);
    CHECK(descriptor.integer_range[0].from_value == 1);
    CHECK(descriptor.integer_range[0].step == 1);
    CHECK(node->get_parameter("terminated_tasks_max_size").as_int() == 100);
    const auto set_result = node->set_parameter(
      rclcpp::Parameter("terminated_tasks_max_size", 0));
    CHECK(!set_result.successful);
  }

  WHEN("terminated_tasks_max_size is 1")
  {
    const auto node = std::make_shared<rclcpp::Node>(
      "test_min_terminated_tasks_dispatcher",
      rclcpp::NodeOptions()
      .context(rcl_context)
      .parameter_overrides(
        {
          rclcpp::Parameter("terminated_tasks_max_size", 1)
        }));

    const auto dispatcher = Dispatcher::make(node);

    rmf_task_msgs::msg::TaskDescription task_desc;
    task_desc.task_type.type = rmf_task_msgs::msg::TaskType::TYPE_LOOP;

    const auto id1 = dispatcher->submit_task(task_desc);
    REQUIRE(id1.has_value());
    REQUIRE(dispatcher->cancel_task(*id1));
    CHECK(dispatcher->active_dispatches().empty());
    REQUIRE(dispatcher->finished_dispatches().size() == 1);
    CHECK(dispatcher->finished_dispatches().count(*id1) == 1);

    const auto id2 = dispatcher->submit_task(task_desc);
    REQUIRE(id2.has_value());
    REQUIRE(dispatcher->cancel_task(*id2));
    CHECK(dispatcher->active_dispatches().empty());
    REQUIRE(dispatcher->finished_dispatches().size() == 1);
    CHECK(dispatcher->finished_dispatches().count(*id1) == 0);
    CHECK(dispatcher->finished_dispatches().count(*id2) == 1);
  }

  WHEN("terminated_tasks_max_size is 2")
  {
    const auto node = std::make_shared<rclcpp::Node>(
      "test_two_terminated_tasks_dispatcher",
      rclcpp::NodeOptions()
      .context(rcl_context)
      .parameter_overrides(
        {
          rclcpp::Parameter("terminated_tasks_max_size", 2)
        }));

    const auto dispatcher = Dispatcher::make(node);

    rmf_task_msgs::msg::TaskDescription task_desc;
    task_desc.task_type.type = rmf_task_msgs::msg::TaskType::TYPE_LOOP;

    const auto id1 = dispatcher->submit_task(task_desc);
    REQUIRE(id1.has_value());
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const auto id2 = dispatcher->submit_task(task_desc);
    REQUIRE(id2.has_value());
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const auto id3 = dispatcher->submit_task(task_desc);
    REQUIRE(id3.has_value());

    REQUIRE(dispatcher->cancel_task(*id1));
    REQUIRE(dispatcher->cancel_task(*id2));
    REQUIRE(dispatcher->finished_dispatches().size() == 2);
    CHECK(dispatcher->finished_dispatches().count(*id1) == 1);
    CHECK(dispatcher->finished_dispatches().count(*id2) == 1);

    REQUIRE(dispatcher->cancel_task(*id3));
    CHECK(dispatcher->active_dispatches().empty());
    REQUIRE(dispatcher->finished_dispatches().size() == 2);
    CHECK(dispatcher->finished_dispatches().count(*id1) == 0);
    CHECK(dispatcher->finished_dispatches().count(*id2) == 1);
    CHECK(dispatcher->finished_dispatches().count(*id3) == 1);
  }

  rclcpp::shutdown(rcl_context);
}

} // namespace rmf_task_ros2
