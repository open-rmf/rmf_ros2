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

#include <rmf_traffic/geometry/Circle.hpp>
#include <rmf_traffic/schedule/Database.hpp>

#include <rmf_traffic_ros2/StandardNames.hpp>
#include <rmf_traffic_ros2/schedule/Negotiation.hpp>

#include <rmf_traffic_msgs/msg/negotiation_conclusion.hpp>
#include <rmf_traffic_msgs/msg/negotiation_notice.hpp>
#include <rmf_traffic_msgs/msg/negotiation_proposal.hpp>
#include <rmf_traffic_msgs/msg/negotiation_rejection.hpp>
#include <rmf_traffic_msgs/msg/negotiation_forfeit.hpp>
#include <rmf_traffic_msgs/msg/negotiation_key.hpp>

#include <rclcpp/rclcpp.hpp>

#include <rmf_utils/catch.hpp>

#include <chrono>
#include <vector>

using namespace std::chrono_literals;

namespace {

using Sequence = rmf_traffic::schedule::Negotiation::VersionedKeySequence;

struct Fixture
{
  std::shared_ptr<rclcpp::Context> context;
  std::shared_ptr<rclcpp::Node> node;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::shared_ptr<rmf_traffic::schedule::Database> database;
  rmf_traffic::schedule::ParticipantId a;
  rmf_traffic::schedule::ParticipantId b;
  rmf_traffic::schedule::ParticipantId c;

  rclcpp::Publisher<rmf_traffic_msgs::msg::NegotiationNotice>::SharedPtr
    notice_pub;
  rclcpp::Publisher<rmf_traffic_msgs::msg::NegotiationProposal>::SharedPtr
    proposal_pub;
  rclcpp::Publisher<rmf_traffic_msgs::msg::NegotiationRejection>::SharedPtr
    rejection_pub;
  rclcpp::Publisher<rmf_traffic_msgs::msg::NegotiationForfeit>::SharedPtr
    forfeit_pub;
  rclcpp::Publisher<rmf_traffic_msgs::msg::NegotiationConclusion>::SharedPtr
    conclusion_pub;

  Fixture()
  {
    context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);

    rclcpp::NodeOptions node_options;
    node_options.context(context);
    node = std::make_shared<rclcpp::Node>(
      "test_negotiation_early_messages", node_options);

    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(
      executor_options);
    executor->add_node(node);

    database = std::make_shared<rmf_traffic::schedule::Database>();
    const rmf_traffic::Profile profile{
      rmf_traffic::geometry::make_final_convex<
        rmf_traffic::geometry::Circle>(0.5)};
    using Description = rmf_traffic::schedule::ParticipantDescription;
    a = database->register_participant(
      Description{"a", "test", Description::Rx::Responsive, profile}).id();
    b = database->register_participant(
      Description{"b", "test", Description::Rx::Responsive, profile}).id();
    c = database->register_participant(
      Description{"c", "test", Description::Rx::Responsive, profile}).id();

    const auto qos = rclcpp::ServicesQoS().reliable().keep_last(1000);
    notice_pub =
      node->create_publisher<rmf_traffic_msgs::msg::NegotiationNotice>(
      rmf_traffic_ros2::NegotiationNoticeTopicName, qos);
    proposal_pub =
      node->create_publisher<rmf_traffic_msgs::msg::NegotiationProposal>(
      rmf_traffic_ros2::NegotiationProposalTopicName, qos);
    rejection_pub =
      node->create_publisher<rmf_traffic_msgs::msg::NegotiationRejection>(
      rmf_traffic_ros2::NegotiationRejectionTopicName, qos);
    forfeit_pub =
      node->create_publisher<rmf_traffic_msgs::msg::NegotiationForfeit>(
      rmf_traffic_ros2::NegotiationForfeitTopicName, qos);
    conclusion_pub =
      node->create_publisher<rmf_traffic_msgs::msg::NegotiationConclusion>(
      rmf_traffic_ros2::NegotiationConclusionTopicName, qos);
  }

  ~Fixture()
  {
    executor->remove_node(node);
    context->shutdown("test finished");
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    const auto stop = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < stop)
      executor->spin_once(10ms);
  }

  template<typename Predicate>
  bool spin_until(Predicate predicate, std::chrono::milliseconds timeout)
  {
    const auto stop = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < stop)
    {
      executor->spin_once(10ms);
      if (predicate())
        return true;
    }
    return predicate();
  }

  void publish_notice(
    uint64_t conflict_version,
    std::vector<rmf_traffic::schedule::ParticipantId> participants = {})
  {
    rmf_traffic_msgs::msg::NegotiationNotice msg;
    msg.conflict_version = conflict_version;
    msg.participants = participants.empty() ?
      std::vector<uint64_t>{a, b} : participants;
    notice_pub->publish(msg);
  }

  // The proposal that participant a's negotiator, running in some other node,
  // would publish for its own root table.
  void publish_root_proposal_of_a(uint64_t conflict_version)
  {
    rmf_traffic_msgs::msg::NegotiationProposal msg;
    msg.conflict_version = conflict_version;
    msg.proposal_version = 1;
    msg.for_participant = a;
    msg.plan_id = 0;
    proposal_pub->publish(msg);
  }

  // The proposal that participant c's negotiator, running in yet another node,
  // would publish to accommodate the root proposal of participant a.
  void publish_proposal_of_c_for_a(uint64_t conflict_version)
  {
    rmf_traffic_msgs::msg::NegotiationProposal msg;
    msg.conflict_version = conflict_version;
    msg.proposal_version = 1;
    msg.for_participant = c;
    msg.to_accommodate = {
      rmf_traffic_msgs::build<rmf_traffic_msgs::msg::NegotiationKey>()
      .participant(a).version(1)};
    msg.plan_id = 0;
    proposal_pub->publish(msg);
  }

  // Participant c, negotiated by yet another node, rejects the root proposal
  // of participant a.
  void publish_rejection_of_a_by_c(uint64_t conflict_version)
  {
    rmf_traffic_msgs::msg::NegotiationRejection msg;
    msg.conflict_version = conflict_version;
    msg.table = {
      rmf_traffic_msgs::build<rmf_traffic_msgs::msg::NegotiationKey>()
      .participant(a).version(1)};
    msg.rejected_by = c;
    rejection_pub->publish(msg);
  }

  // Participant a forfeits its root table before proposing anything.
  void publish_root_forfeit_of_a(uint64_t conflict_version)
  {
    rmf_traffic_msgs::msg::NegotiationForfeit msg;
    msg.conflict_version = conflict_version;
    msg.table = {
      rmf_traffic_msgs::build<rmf_traffic_msgs::msg::NegotiationKey>()
      .participant(a).version(0)};
    forfeit_pub->publish(msg);
  }

  // The schedule node abandons a negotiation.
  void publish_conclusion(uint64_t conflict_version)
  {
    rmf_traffic_msgs::msg::NegotiationConclusion msg;
    msg.conflict_version = conflict_version;
    msg.resolved = false;
    conclusion_pub->publish(msg);
  }

  // Wait until the subscriptions of the Negotiation under test have matched
  // the publishers that stand in for the schedule node and the other fleet
  // adapters.
  bool wait_for_discovery()
  {
    return spin_until(
      [&]()
      {
        return notice_pub->get_subscription_count() >= 1
          && proposal_pub->get_subscription_count() >= 1
          && rejection_pub->get_subscription_count() >= 1
          && forfeit_pub->get_subscription_count() >= 1
          && conclusion_pub->get_subscription_count() >= 1;
      }, 5000ms);
  }
};

bool contains_response(
  const std::vector<Sequence>& responses,
  const std::vector<rmf_traffic::schedule::ParticipantId>& participants)
{
  for (const auto& sequence : responses)
  {
    if (sequence.size() != participants.size())
      continue;

    bool match = true;
    for (std::size_t i = 0; i < sequence.size(); ++i)
    {
      if (sequence[i].participant != participants[i])
      {
        match = false;
        break;
      }
    }

    if (match)
      return true;
  }

  return false;
}

} // anonymous namespace

//==============================================================================
SCENARIO("Negotiation messages that arrive before the notice are not lost")
{
  Fixture f;

  // The Negotiation only manages a negotiator for participant b. Participant
  // a is negotiated by another node, whose messages we publish by hand.
  rmf_traffic_ros2::schedule::Negotiation negotiation(*f.node, f.database);

  std::vector<Sequence> responses;
  const auto handle = negotiation.register_negotiator(
    f.b,
    [&](
      rmf_traffic_ros2::schedule::Negotiation::TableViewPtr view,
      rmf_traffic_ros2::schedule::Negotiation::ResponderPtr responder)
    {
      responses.push_back(view->sequence());
      responder->submit(0, {});
    });

  REQUIRE(f.wait_for_discovery());

  WHEN("The proposal of participant a arrives after the notice")
  {
    f.publish_notice(1);
    f.spin_for(500ms);
    f.publish_root_proposal_of_a(1);

    THEN("Participant b responds to the proposal of participant a")
    {
      CHECK(f.spin_until(
          [&]() { return contains_response(responses, {f.a, f.b}); },
          2000ms));
    }
  }

  WHEN("The proposal of participant a arrives before the notice")
  {
    // The notice comes from the schedule node while proposals come from other
    // fleet adapters, so a fast negotiator can beat the notice.
    f.publish_root_proposal_of_a(1);
    f.spin_for(500ms);
    f.publish_notice(1);

    THEN("Participant b still responds to the proposal of participant a")
    {
      CHECK(f.spin_until(
          [&]() { return contains_response(responses, {f.a, f.b}); },
          2000ms));
    }
  }

  WHEN("A forfeit by participant a arrives before the notice")
  {
    f.publish_root_forfeit_of_a(1);
    f.spin_for(500ms);
    f.publish_notice(1);

    THEN("The root table of participant a is forfeited")
    {
      CHECK(f.spin_until(
          [&]()
          {
            const auto view = negotiation.table_view(1, {f.a});
            return view && view->forfeited();
          }, 2000ms));
    }
  }

  WHEN("A proposal and its rejection both arrive before the notice")
  {
    // Participant c belongs to a third node, which can receive the proposal of
    // participant a and reject it before the notice reaches us.
    f.publish_root_proposal_of_a(1);
    f.publish_rejection_of_a_by_c(1);
    f.spin_for(500ms);
    f.publish_notice(1, {f.a, f.b, f.c});

    THEN("The root table of participant a is rejected")
    {
      CHECK(f.spin_until(
          [&]()
          {
            const auto view = negotiation.table_view(1, {f.a});
            return view && view->rejected();
          }, 2000ms));
    }
  }

  WHEN("A conclusion arrives before the notice")
  {
    // The proposal is held for a notice that might still be on its way, but
    // the conclusion tells us that the negotiation is over.
    f.publish_root_proposal_of_a(1);
    f.spin_for(500ms);
    f.publish_conclusion(1);
    f.spin_for(500ms);
    f.publish_notice(1);

    THEN("The held proposal is not applied to a later notice")
    {
      // Participant b answers its own root table, so the notice was received.
      REQUIRE(f.spin_until(
          [&]() { return contains_response(responses, {f.b}); }, 2000ms));
      f.spin_for(500ms);
      CHECK_FALSE(contains_response(responses, {f.a, f.b}));
    }
  }

  WHEN("Proposals that build on each other arrive before the notice")
  {
    // Participant c accommodates participant a, and its proposal arrives even
    // before the proposal of participant a that it builds on.
    f.publish_proposal_of_c_for_a(1);
    f.publish_root_proposal_of_a(1);
    f.spin_for(500ms);
    f.publish_notice(1, {f.a, f.b, f.c});

    THEN("Participant b responds to both proposals")
    {
      CHECK(f.spin_until(
          [&]()
          {
            return contains_response(responses, {f.a, f.b})
              && contains_response(responses, {f.a, f.c, f.b});
          }, 2000ms));
    }
  }

  WHEN("Many stale messages are held when the versions start again from zero")
  {
    // Messages from before a restart of the schedule node fill the store of
    // early messages. Its limit is max_early_negotiations in Negotiation.cpp.
    for (uint64_t v = 1000; v < 1000 + 32; ++v)
      f.publish_root_forfeit_of_a(v);
    f.spin_for(500ms);

    // After the restart, the versions start from zero again.
    f.publish_root_proposal_of_a(1);
    f.spin_for(100ms);
    f.publish_root_forfeit_of_a(2);
    f.spin_for(500ms);
    f.publish_notice(1);

    THEN("The new messages are kept and the stale ones are dropped")
    {
      CHECK(f.spin_until(
          [&]() { return contains_response(responses, {f.a, f.b}); },
          2000ms));
    }
  }
}
