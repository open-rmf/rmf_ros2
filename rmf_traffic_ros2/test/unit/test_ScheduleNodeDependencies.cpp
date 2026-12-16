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
#include <rmf_traffic/Route.hpp>
#include <rmf_traffic/schedule/Participant.hpp>

#include <rmf_traffic_ros2/StandardNames.hpp>
#include <rmf_traffic_ros2/Time.hpp>
#include <rmf_traffic_ros2/schedule/Node.hpp>
#include <rmf_traffic_ros2/schedule/Writer.hpp>

#include <rmf_traffic_msgs/msg/negotiation_notice.hpp>

#include <rclcpp/rclcpp.hpp>

#include <rmf_utils/catch.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <vector>

using namespace std::chrono_literals;

namespace {

using NegotiationNotice = rmf_traffic_msgs::msg::NegotiationNotice;

struct Fixture
{
  std::shared_ptr<rclcpp::Context> context;
  std::shared_ptr<rclcpp::Node> schedule_node;
  std::shared_ptr<rclcpp::Node> node;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::shared_ptr<rmf_traffic_ros2::schedule::Writer> writer;
  std::filesystem::path log_file;
  rclcpp::Subscription<NegotiationNotice>::SharedPtr notice_sub;
  std::vector<NegotiationNotice> notices;

  Fixture()
  {
    context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);

    log_file = std::filesystem::temp_directory_path()
      / ("test_schedule_node_dependencies_"
      + std::to_string(std::chrono::steady_clock::now()
      .time_since_epoch().count()) + ".yaml");

    rclcpp::NodeOptions schedule_options;
    schedule_options.context(context);
    schedule_options.parameter_overrides(
      {{"log_file_location", log_file.string()}});
    schedule_node = rmf_traffic_ros2::schedule::make_node(schedule_options);

    rclcpp::NodeOptions node_options;
    node_options.context(context);
    node = std::make_shared<rclcpp::Node>(
      "test_schedule_node_dependencies", node_options);

    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context;
    executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(
      executor_options);
    executor->add_node(schedule_node);
    executor->add_node(node);

    notice_sub = node->create_subscription<NegotiationNotice>(
      rmf_traffic_ros2::NegotiationNoticeTopicName,
      rclcpp::ServicesQoS().reliable().keep_last(1000),
      [this](const NegotiationNotice& msg)
      {
        notices.push_back(msg);
      });

    writer = rmf_traffic_ros2::schedule::Writer::make(node);
    REQUIRE(spin_until([&]() { return writer->ready(); }, 10s));
  }

  ~Fixture()
  {
    executor->remove_node(node);
    executor->remove_node(schedule_node);
    context->shutdown("test finished");
    std::error_code ec;
    std::filesystem::remove(log_file, ec);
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

  rmf_traffic::schedule::Participant make_participant(const std::string& name)
  {
    using Description = rmf_traffic::schedule::ParticipantDescription;
    const rmf_traffic::Profile profile{
      rmf_traffic::geometry::make_final_convex<
        rmf_traffic::geometry::Circle>(0.5)};
    auto future = writer->make_participant(
      Description{name, "test", Description::Rx::Responsive, profile});
    REQUIRE(spin_until(
        [&]() { return future.wait_for(0s) == std::future_status::ready; },
        10s));
    return future.get();
  }

  bool notice_for(
    const rmf_traffic::schedule::Participant& p0,
    const rmf_traffic::schedule::Participant& p1) const
  {
    for (const auto& n : notices)
    {
      const auto& ps = n.participants;
      const bool has_0 = std::find(ps.begin(), ps.end(), p0.id()) != ps.end();
      const bool has_1 = std::find(ps.begin(), ps.end(), p1.id()) != ps.end();
      if (has_0 && has_1)
        return true;
    }
    return false;
  }
};

rmf_traffic::Trajectory make_trajectory(
  rmf_traffic::Time start,
  const std::vector<std::array<double, 3>>& points)
{
  rmf_traffic::Trajectory trajectory;
  for (const auto& [x, y, t] : points)
  {
    trajectory.insert(
      start + rmf_traffic::time::from_seconds(t),
      Eigen::Vector3d(x, y, 0.0),
      Eigen::Vector3d::Zero());
  }
  return trajectory;
}

} // anonymous namespace

//==============================================================================
SCENARIO("Schedule node conflict detection for routes with dependencies")
{
  Fixture fixture;
  auto r = fixture.make_participant("r");
  auto p = fixture.make_participant("p");
  const auto start = rmf_traffic_ros2::convert(fixture.node->now()) + 60s;

  GIVEN("r passes a crossing before p parks on it")
  {
    // p arrives on the crossing at (5, 0) at 25s and stays there until 35s.
    const auto p_plan = p.assign_plan_id();
    const auto p_trajectory = make_trajectory(
      start, {{5, -5, 20}, {5, 0, 25}, {5, 0, 35}, {5, 5, 40}});
    p.set(p_plan, {rmf_traffic::Route{"L1", p_trajectory}});

    // r drives through the crossing at 5s.
    const auto r_plan = r.assign_plan_id();
    rmf_traffic::Route r_route{
      "L1", make_trajectory(start, {{0, 0, 0}, {10, 0, 10}})};

    WHEN("r has no dependency on p")
    {
      r.set(r_plan, {r_route});
      fixture.spin_until([]() { return false; }, 1s);
      REQUIRE_FALSE(fixture.notice_for(r, p));

      THEN("A delay that puts r on the crossing with p raises a conflict")
      {
        r.cumulative_delay(r_plan, 22s);
        CHECK(fixture.spin_until(
            [&]() { return fixture.notice_for(r, p); }, 3s));
      }
    }

    WHEN("r has the dependency that a negotiation adds past the route ends")
    {
      // After r accommodates p in a negotiation, the fleet adapter adds this
      // dependency to every route that r submits.
      r_route.add_dependency(
        r_route.trajectory().size(),
        rmf_traffic::Dependency{
          p.id(), p_plan, 0, p_trajectory.size()});
      r.set(r_plan, {r_route});
      fixture.spin_until([]() { return false; }, 1s);
      REQUIRE_FALSE(fixture.notice_for(r, p));

      THEN("A delay that puts r on the crossing with p raises a conflict")
      {
        r.cumulative_delay(r_plan, 22s);
        CHECK(fixture.spin_until(
            [&]() { return fixture.notice_for(r, p); }, 3s));
      }
    }
  }

  GIVEN("r waits for p to leave the crossing before it goes through")
  {
    // p is on the crossing at (5, 0) from 5s to 15s and reaches (5, 5) at 20s.
    const auto p_plan = p.assign_plan_id();
    const std::vector<rmf_traffic::Route> p_itinerary = {rmf_traffic::Route{
        "L1", make_trajectory(
          start, {{5, -5, 0}, {5, 0, 5}, {5, 0, 15}, {5, 5, 20}})}};

    // r waits at (3, 0) and its trajectory estimates that it can leave at 10s,
    // which would put it on the crossing while p is still there. Its
    // dependency says that everything after it reaches (3, 0) waits for p to
    // reach (5, 5).
    const auto r_plan = r.assign_plan_id();
    const rmf_traffic::Route r_route_without_dependency{
      "L1", make_trajectory(
        start, {{0, 0, 0}, {3, 0, 3}, {3, 0, 10}, {8, 0, 15}})};
    auto r_route = r_route_without_dependency;
    r_route.add_dependency(1, rmf_traffic::Dependency{p.id(), p_plan, 0, 3});

    // Without the dependency, the same routes conflict. Submitting r's route
    // again without it, after the routes being checked, shows that the
    // schedule node has received both routes and checks this pair.
    const auto check_control = [&]()
      {
        r.set(r.assign_plan_id(), {r_route_without_dependency});
        CHECK(fixture.spin_until(
            [&]() { return fixture.notice_for(r, p); }, 3s));
      };

    WHEN("p submits its route before r")
    {
      // The schedule node checks the new route of r against the route of p,
      // which it already has.
      p.set(p_plan, p_itinerary);
      fixture.spin_until([]() { return false; }, 1s);
      r.set(r_plan, {r_route});

      THEN("The schedule does not raise a conflict")
      {
        CHECK_FALSE(fixture.spin_until(
            [&]() { return fixture.notice_for(r, p); }, 2s));
        check_control();
      }
    }

    WHEN("p submits its route after r")
    {
      // The schedule node checks the new route of p against the route of r,
      // which it already has, so the dependency is found on the other side.
      r.set(r_plan, {r_route});
      fixture.spin_until([]() { return false; }, 1s);
      p.set(p_plan, p_itinerary);

      THEN("The schedule does not raise a conflict")
      {
        CHECK_FALSE(fixture.spin_until(
            [&]() { return fixture.notice_for(r, p); }, 2s));
        check_control();
      }
    }
  }
}
