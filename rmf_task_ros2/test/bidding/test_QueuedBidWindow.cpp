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

#include <rmf_task_ros2/StandardNames.hpp>
#include <rmf_task_ros2/bidding/AsyncBidder.hpp>
#include <rmf_task_ros2/bidding/Auctioneer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmf_traffic_ros2/Time.hpp>

#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>
#include <rmf_utils/catch.hpp>

namespace rmf_task_ros2 {
namespace bidding {

namespace {

BidNoticeMsg make_notice(
  const std::string& task_id,
  const builtin_interfaces::msg::Duration& window)
{
  BidNoticeMsg notice;
  notice.task_id = task_id;
  notice.time_window = window;
  notice.request = "{\"category\":\"patrol\"}";
  return notice;
}

void spin_for(
  rclcpp::executors::SingleThreadedExecutor& executor,
  double seconds)
{
  std::promise<void> ready_promise;
  std::shared_future<void> ready_future(ready_promise.get_future());
  executor.spin_until_future_complete(
    ready_future, rmf_traffic::time::from_seconds(seconds));
}

bool saw_notice(
  const std::vector<std::string>& notices,
  const std::string& task_id)
{
  return std::find(notices.begin(), notices.end(), task_id) != notices.end();
}

} // anonymous namespace

//==============================================================================
SCENARIO(
  "Queued task waits for its own auction after a delayed award ack",
  "[QueuedBidWindow]")
{
  const auto window =
    rmf_traffic_ros2::convert(rmf_traffic::time::from_seconds(2.0));

  const auto rcl_context = std::make_shared<rclcpp::Context>();
  rcl_context->init(0, nullptr);
  const auto node = rclcpp::Node::make_shared(
    "test_queued_bid_window", rclcpp::NodeOptions().context(rcl_context));

  std::vector<std::string> notices;
  std::unordered_map<std::string, std::optional<std::string>> results;

  auto auctioneer = Auctioneer::make(
    node,
    [&](const auto& task_id, const auto winner, const auto&)
    {
      if (winner)
        results[task_id] = winner->fleet_name;
      else
        results[task_id] = std::nullopt;
    },
    nullptr);

  const auto qos = rclcpp::ServicesQoS().reliable();
  const auto notice_sub = node->create_subscription<BidNoticeMsg>(
    rmf_task_ros2::BidNoticeTopicName, qos,
    [&](const BidNoticeMsg::UniquePtr msg)
    {
      notices.push_back(msg->task_id);
    });

  const auto now = std::chrono::steady_clock::now();
  auto make_bidder = [&](bool bid_on_task_a)
  {
    return AsyncBidder::make(
      node,
      [&now, bid_on_task_a](const auto& notice, auto respond)
      {
        if (!bid_on_task_a && notice.task_id == "task_a")
          return;
        Response::Proposal proposal;
        proposal.fleet_name = "queued_bidder";
        proposal.finish_time = now + std::chrono::seconds(10);
        respond(Response{proposal, {}});
      });
  };

  rclcpp::ExecutorOptions exec_options;
  exec_options.context = rcl_context;
  rclcpp::executors::SingleThreadedExecutor executor(exec_options);
  executor.add_node(node);
  REQUIRE(notice_sub);

  WHEN("One task is queued while the previous award is unacknowledged")
  {
    const auto bidder = make_bidder(true);
    REQUIRE(bidder);
    auctioneer->request_bid(make_notice("task_a", window));
    spin_for(executor, 2.5);

    REQUIRE(results.count("task_a") == 1);
    REQUIRE(results["task_a"].has_value());
    CHECK(*results["task_a"] == "queued_bidder");
    REQUIRE(notices.size() == 1);
    CHECK(notices.front() == "task_a");

    // Hold the award acknowledgement and queue the next task. Waiting past
    // task B's bidding window must not conclude B before its notice is sent.
    auctioneer->request_bid(make_notice("task_b", window));
    spin_for(executor, 2.5);

    CHECK(results.count("task_b") == 0);
    CHECK_FALSE(saw_notice(notices, "task_b"));

    auctioneer->ready_for_next_bid();
    spin_for(executor, 2.5);

    REQUIRE(saw_notice(notices, "task_b"));
    REQUIRE(results.count("task_b") == 1);
    REQUIRE(results["task_b"].has_value());
    CHECK(*results["task_b"] == "queued_bidder");
  }

  WHEN("Several tasks are queued while the previous award is unacknowledged")
  {
    const auto bidder = make_bidder(true);
    REQUIRE(bidder);
    auctioneer->request_bid(make_notice("task_a", window));
    spin_for(executor, 2.5);
    REQUIRE(results.count("task_a") == 1);
    REQUIRE(results["task_a"].has_value());

    auctioneer->request_bid(make_notice("task_b", window));
    auctioneer->request_bid(make_notice("task_c", window));
    spin_for(executor, 2.5);

    CHECK(results.count("task_b") == 0);
    CHECK(results.count("task_c") == 0);
    CHECK_FALSE(saw_notice(notices, "task_b"));
    CHECK_FALSE(saw_notice(notices, "task_c"));

    auctioneer->ready_for_next_bid();
    spin_for(executor, 2.5);

    REQUIRE(saw_notice(notices, "task_b"));
    REQUIRE(results.count("task_b") == 1);
    REQUIRE(results["task_b"].has_value());
    CHECK(results.count("task_c") == 0);
    CHECK_FALSE(saw_notice(notices, "task_c"));

    auctioneer->ready_for_next_bid();
    spin_for(executor, 2.5);

    REQUIRE(saw_notice(notices, "task_c"));
    REQUIRE(results.count("task_c") == 1);
    REQUIRE(results["task_c"].has_value());
  }

  WHEN("The previous auction has no winner")
  {
    const auto bidder = make_bidder(false);
    REQUIRE(bidder);
    auctioneer->request_bid(make_notice("task_a", window));
    spin_for(executor, 2.5);

    REQUIRE(results.count("task_a") == 1);
    CHECK_FALSE(results["task_a"].has_value());

    auctioneer->request_bid(make_notice("task_b", window));
    spin_for(executor, 2.5);

    CHECK(results.count("task_b") == 0);
    CHECK_FALSE(saw_notice(notices, "task_b"));

    auctioneer->ready_for_next_bid();
    spin_for(executor, 2.5);

    REQUIRE(saw_notice(notices, "task_b"));
    REQUIRE(results.count("task_b") == 1);
    REQUIRE(results["task_b"].has_value());
  }

  WHEN("A late response from the previous auction arrives")
  {
    const auto bidder = make_bidder(true);
    REQUIRE(bidder);
    auctioneer->request_bid(make_notice("task_a", window));
    spin_for(executor, 2.5);
    REQUIRE(results.count("task_a") == 1);

    auctioneer->request_bid(make_notice("task_b", window));

    auto response_pub = node->create_publisher<BidResponseMsg>(
      rmf_task_ros2::BidResponseTopicName, qos);
    BidResponseMsg late_response;
    late_response.task_id = "task_a";
    late_response.has_proposal = true;
    late_response.proposal.fleet_name = "late_fleet";
    response_pub->publish(late_response);

    spin_for(executor, 2.5);

    CHECK(results.count("task_b") == 0);
    CHECK_FALSE(saw_notice(notices, "task_b"));

    auctioneer->ready_for_next_bid();
    spin_for(executor, 2.5);

    REQUIRE(saw_notice(notices, "task_b"));
    REQUIRE(results.count("task_b") == 1);
    REQUIRE(results["task_b"].has_value());
    CHECK(*results["task_b"] == "queued_bidder");
  }

  rclcpp::shutdown(rcl_context);
}

} // namespace bidding
} // namespace rmf_task_ros2
