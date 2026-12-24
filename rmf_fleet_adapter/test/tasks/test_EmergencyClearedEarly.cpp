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

#include <rmf_fleet_adapter/agv/RobotCommandHandle.hpp>
#include <rmf_fleet_adapter/agv/test/MockAdapter.hpp>
#include <rmf_fleet_adapter/StandardNames.hpp>

#include <rmf_traffic/geometry/Circle.hpp>
#include <rmf_traffic_ros2/StandardNames.hpp>
#include <rmf_traffic_ros2/Time.hpp>

#include <rmf_battery/agv/BatterySystem.hpp>
#include <rmf_battery/agv/SimpleMotionPowerSink.hpp>
#include <rmf_battery/agv/SimpleDevicePowerSink.hpp>

#include <rmf_dispenser_msgs/msg/dispenser_request.hpp>
#include <rmf_dispenser_msgs/msg/dispenser_result.hpp>
#include <rmf_fleet_msgs/msg/emergency_signal.hpp>

#include <rmf_utils/catch.hpp>

#include "../thread_cooldown.hpp"

#include <condition_variable>

namespace {

using namespace std::chrono_literals;

//==============================================================================
/// Remembers where the robot was last sent. The robot never gets there.
class RecordingRobotCommand : public rmf_fleet_adapter::agv::RobotCommandHandle
{
public:

  void follow_new_path(
    const std::vector<rmf_traffic::agv::Plan::Waypoint>& waypoints,
    ArrivalEstimator,
    RequestCompleted) final
  {
    std::lock_guard<std::mutex> lock(_mutex);
    _destination = waypoints.back().graph_index();
    _cv.notify_all();
  }

  void stop() final {}

  void dock(const std::string&, RequestCompleted) final {}

  bool wait_for_destination(const std::size_t destination)
  {
    std::unique_lock<std::mutex> lock(_mutex);
    return _cv.wait_for(
      lock, 15s, [&]() { return _destination == destination; });
  }

private:
  std::mutex _mutex;
  std::condition_variable _cv;
  std::optional<std::size_t> _destination;
};

} // anonymous namespace

//==============================================================================
SCENARIO("Emergency is cleared while the robot is being loaded")
{
  rmf_fleet_adapter_test::thread_cooldown = true;

  const std::string test_map_name = "test_map";
  const std::size_t pickup = 0;
  const std::size_t dropoff = 1;
  const std::size_t parking_spot = 2;
  rmf_traffic::agv::Graph graph;
  graph.add_waypoint(test_map_name, {0.0, 0.0}).set_charger(true);
  graph.add_waypoint(test_map_name, {10.0, 0.0});
  graph.add_waypoint(test_map_name, {0.0, 10.0}).set_parking_spot(true);
  for (const auto w : {dropoff, parking_spot})
  {
    graph.add_lane(pickup, w);
    graph.add_lane(w, pickup);
  }
  REQUIRE(graph.add_key("pickup", pickup));
  REQUIRE(graph.add_key("dropoff", dropoff));

  const rmf_traffic::Profile profile{
    rmf_traffic::geometry::make_final_convex<
      rmf_traffic::geometry::Circle>(1.0)
  };
  const rmf_traffic::agv::VehicleTraits traits{
    {0.7, 0.3},
    {1.0, 0.45},
    profile
  };

  auto rcl_context = std::make_shared<rclcpp::Context>();
  rcl_context->init(0, nullptr);
  rmf_fleet_adapter::agv::test::MockAdapter adapter(
    "test_EmergencyClearedEarly", rclcpp::NodeOptions().context(rcl_context));
  const auto node = adapter.node();

  // The emergency topic is transient local, so a message from an earlier run
  // of this scenario can still arrive. The fleet name must not repeat.
  const std::string fleet_name = "fleet_" + std::to_string(
    std::chrono::steady_clock::now().time_since_epoch().count());
  const auto fleet = adapter.add_fleet(fleet_name, traits, graph);

  using namespace rmf_battery::agv;
  const auto battery = std::make_shared<BatterySystem>(
    *BatterySystem::make(24.0, 40.0, 8.8));
  const auto motion_sink = std::make_shared<SimpleMotionPowerSink>(
    *battery, *MechanicalSystem::make(70.0, 40.0, 0.22));
  const auto device_sink = std::make_shared<SimpleDevicePowerSink>(
    *battery, *PowerSystem::make(20.0));
  fleet->set_task_planner_params(
    battery, motion_sink, device_sink, device_sink, 0.2, 1.0, false);

  const auto accept =
    [](const nlohmann::json&,
    rmf_fleet_adapter::agv::FleetUpdateHandle::Confirmation& confirm)
    {
      confirm.accept();
    };
  fleet->consider_delivery_requests(accept, accept);

  // The robot is already at the pickup, so the delivery begins with loading
  const auto robot = std::make_shared<RecordingRobotCommand>();
  fleet->add_robot(
    robot, "R0", profile,
    {{rmf_traffic_ros2::convert(node->now()), pickup, 0.0}},
    [](rmf_fleet_adapter::agv::RobotUpdateHandlePtr updater)
    {
      updater->update_battery_soc(1.0);
    });

  using DispenserRequest = rmf_dispenser_msgs::msg::DispenserRequest;
  std::promise<std::string> loading_promise;
  auto loading = loading_promise.get_future();
  bool received = false;
  const auto dispenser_sub = node->create_subscription<DispenserRequest>(
    rmf_fleet_adapter::DispenserRequestTopicName, rclcpp::SystemDefaultsQoS(),
    [&](const DispenserRequest::SharedPtr msg)
    {
      if (!received)
        loading_promise.set_value(msg->request_guid);
      received = true;
    });

  using DispenserResult = rmf_dispenser_msgs::msg::DispenserResult;
  const auto dispenser_pub = node->create_publisher<DispenserResult>(
    rmf_fleet_adapter::DispenserResultTopicName, rclcpp::SystemDefaultsQoS());

  using EmergencySignal = rmf_fleet_msgs::msg::EmergencySignal;
  const auto emergency_pub = node->create_publisher<EmergencySignal>(
    rmf_traffic_ros2::EmergencySignalTopicName,
    rclcpp::SystemDefaultsQoS().keep_last(10).reliable().transient_local());

  adapter.start();

  // Wait for the task manager to start
  std::this_thread::sleep_for(1s);

  adapter.dispatch_task(
    "delivery",
    {
      {"category", "delivery"},
      {"description", {
          {"pickup", {{"place", "pickup"}, {"handler", "dispenser"},
              {"payload", nlohmann::json::array()}}},
          {"dropoff", {{"place", "dropoff"}, {"handler", "ingestor"},
              {"payload", nlohmann::json::array()}}}
        }}
    });
  REQUIRE(loading.wait_for(15s) == std::future_status::ready);

  const auto set_emergency =
    [&](const bool is_emergency)
    {
      EmergencySignal msg;
      msg.is_emergency = is_emergency;
      msg.fleet_names = {fleet_name};
      emergency_pub->publish(msg);
      std::this_thread::sleep_for(500ms);
    };

  const auto finish_loading =
    [&]()
    {
      DispenserResult msg;
      msg.time = node->now();
      msg.status = DispenserResult::SUCCESS;
      msg.source_guid = "dispenser";
      msg.request_guid = loading.get();
      dispenser_pub->publish(msg);
    };

  WHEN("The emergency ends before the loading is finished")
  {
    set_emergency(true);
    set_emergency(false);
    finish_loading();
    CHECK(robot->wait_for_destination(dropoff));
  }

  WHEN("The emergency ends after the loading is finished")
  {
    set_emergency(true);
    finish_loading();
    CHECK(robot->wait_for_destination(parking_spot));
    set_emergency(false);
    CHECK(robot->wait_for_destination(dropoff));
  }

  adapter.stop();
}
