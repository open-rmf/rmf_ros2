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

#ifndef SRC__RMF_FLEET_ADAPTER__AGV__INTERNAL_FLEETUPDATEHANDLE_HPP
#define SRC__RMF_FLEET_ADAPTER__AGV__INTERNAL_FLEETUPDATEHANDLE_HPP

#include <std_msgs/msg/string.hpp>

#include <rmf_task_msgs/msg/loop.hpp>

#include <rmf_task_ros2/bidding/AsyncBidder.hpp>

#include <rmf_task_msgs/msg/dispatch_command.hpp>
#include <rmf_task_msgs/msg/dispatch_ack.hpp>

#include <rmf_task/TaskPlanner.hpp>
#include <rmf_task/Request.hpp>
#include <rmf_task/requests/Clean.hpp>
#include <rmf_task/BinaryPriorityScheme.hpp>

#include <rmf_building_map_msgs/msg/graph.hpp>

#include <rmf_fleet_msgs/msg/dock_summary.hpp>
#include <rmf_fleet_msgs/msg/lane_states.hpp>
#include <rmf_fleet_msgs/msg/robot_lane_request.hpp>
#include <rmf_fleet_msgs/msg/robot_lane_state.hpp>
#include <rmf_fleet_msgs/msg/charging_assignments.hpp>
#include <rmf_fleet_msgs/msg/emergency_signal.hpp>
#include <rmf_zone_msgs/msg/zone_state.hpp>
#include <std_msgs/msg/bool.hpp>

#include <rmf_fleet_adapter/agv/FleetUpdateHandle.hpp>
#include <rmf_fleet_adapter/StandardNames.hpp>

#include "Node.hpp"
#include "RobotContext.hpp"
#include "internal_ZoneBounds.hpp"
#include "../phases/Utils.hpp"
#include "../TaskManager.hpp"
#include <rmf_websocket/BroadcastClient.hpp>

#include <rmf_traffic/schedule/Mirror.hpp>
#include <rmf_traffic/agv/Interpolate.hpp>
#include <rmf_traffic/Trajectory.hpp>
#include <rmf_traffic/agv/LaneClosure.hpp>

#include <rmf_traffic_ros2/schedule/Writer.hpp>
#include <rmf_traffic_ros2/schedule/Negotiation.hpp>
#include <rmf_traffic_ros2/Time.hpp>

#include <nlohmann/json.hpp>
#include <nlohmann/json-schema.hpp>
#include <rmf_api_msgs/schemas/fleet_state_update.hpp>
#include <rmf_api_msgs/schemas/fleet_state.hpp>
#include <rmf_api_msgs/schemas/robot_state.hpp>
#include <rmf_api_msgs/schemas/location_2D.hpp>
#include <rmf_api_msgs/schemas/fleet_log_update.hpp>
#include <rmf_api_msgs/schemas/fleet_log.hpp>
#include <rmf_api_msgs/schemas/log_entry.hpp>
#include <rmf_api_msgs/schemas/commission.hpp>

#include <rmf_fleet_adapter/schemas/event_description__perform_action.hpp>

#include <iostream>
#include <set>
#include <unordered_set>
#include <optional>
#ifdef __GLIBC__
#include <malloc.h>
#endif

namespace rmf_fleet_adapter {
namespace agv {

//==============================================================================
struct TaskActivation
{
  rmf_task::ActivatorPtr task;
  rmf_task_sequence::Phase::ActivatorPtr phase;
  rmf_task_sequence::Event::InitializerPtr event;
};

//==============================================================================
using EventDescriptionDeserializer =
  std::function<DeserializedEvent(const nlohmann::json&)>;

//==============================================================================
using DeserializedPlace =
  DeserializedDescription<std::optional<rmf_traffic::agv::Plan::Goal>>;

//==============================================================================
using DeserializedZone =
  DeserializedDescription<std::optional<std::string>>;

//==============================================================================
using DeserializedZoneWaypoint =
  DeserializedDescription<std::optional<std::string>>;

//==============================================================================
using DeserializedZoneGroup =
  DeserializedDescription<std::optional<std::string>>;

//==============================================================================
using PlaceDeserializer =
  std::function<DeserializedPlace(const nlohmann::json&)>;

//==============================================================================
using ZoneDeserializer =
  std::function<DeserializedZone(const nlohmann::json&)>;

//==============================================================================
using ZoneWaypointDeserializer =
  std::function<DeserializedZoneWaypoint(
    const std::string& zone_name, const nlohmann::json&)>;

//==============================================================================
using ZoneGroupDeserializer =
  std::function<DeserializedZoneGroup(
    const std::string& zone_name, const nlohmann::json&)>;

//==============================================================================
struct TaskDeserialization
{
  DeserializeJSONPtr<DeserializedTask> task;
  DeserializeJSONPtr<DeserializedPhase> phase;
  DeserializeJSONPtr<DeserializedEvent> event;
  PlaceDeserializer place;
  ZoneDeserializer zone;
  ZoneWaypointDeserializer zone_waypoint;
  ZoneGroupDeserializer zone_group;

  std::shared_ptr<FleetUpdateHandle::ConsiderRequest> consider_pickup;
  std::shared_ptr<FleetUpdateHandle::ConsiderRequest> consider_dropoff;
  std::shared_ptr<FleetUpdateHandle::ConsiderRequest> consider_clean;
  std::shared_ptr<FleetUpdateHandle::ConsiderRequest> consider_patrol;
  std::shared_ptr<FleetUpdateHandle::ConsiderRequest> consider_composed;
  std::shared_ptr<FleetUpdateHandle::ConsiderRequest> consider_zone;
  // Map category string to its ConsiderRequest for PerformAction events
  std::shared_ptr<std::unordered_map<
      std::string, FleetUpdateHandle::ConsiderRequest>> consider_actions;

  void add_schema(const nlohmann::json& schema);

  nlohmann::json_schema::json_validator make_validator(
    nlohmann::json schema) const;

  std::shared_ptr<nlohmann::json_schema::json_validator> make_validator_shared(
    nlohmann::json schema) const;

  TaskDeserialization();
private:
  using SchemaDictionary = std::unordered_map<std::string, nlohmann::json>;
  std::shared_ptr<SchemaDictionary> _schema_dictionary;
  std::function<void(const nlohmann::json_uri&, nlohmann::json&)> _loader;
};

//==============================================================================
/// This abstract interface class allows us to use the same implementation of
/// FleetUpdateHandle whether we are running it in a distributed system or in a
/// single-process testing environment.
class ParticipantFactory
{
public:

  using ReadyCallback = std::function<void(rmf_traffic::schedule::Participant)>;

  virtual void async_make_participant(
    rmf_traffic::schedule::ParticipantDescription description,
    ReadyCallback ready_callback) = 0;

  virtual ~ParticipantFactory() = default;
};

//==============================================================================
class SimpleParticipantFactory : public ParticipantFactory
{
public:

  SimpleParticipantFactory(
    std::shared_ptr<rmf_traffic::schedule::Writer> writer)
  : _writer{std::move(writer)}
  {
    // Do nothing
  }

  void async_make_participant(
    rmf_traffic::schedule::ParticipantDescription description,
    ReadyCallback ready_callback) final
  {
    ready_callback(
      rmf_traffic::schedule::make_participant(
        std::move(description),
        _writer,
        nullptr)
    );
  }

private:
  std::shared_ptr<rmf_traffic::schedule::Writer> _writer;
};

//==============================================================================
class ParticipantFactoryRos2 : public ParticipantFactory
{
public:

  ParticipantFactoryRos2(
    rmf_traffic_ros2::schedule::WriterPtr writer)
  : _writer{std::move(writer)}
  {
    // Do nothing
  }

  void async_make_participant(
    rmf_traffic::schedule::ParticipantDescription description,
    ReadyCallback ready_callback) final
  {
    _writer->async_make_participant(
      std::move(description),
      std::move(ready_callback));
  }

private:
  rmf_traffic_ros2::schedule::WriterPtr _writer;
};

//==============================================================================
struct ExpectedState
{
  RobotContextPtr context;
  rmf_task::State state;
};

//==============================================================================
struct Expectations
{
  std::vector<ExpectedState> states;
  std::vector<rmf_task::ConstRequestPtr> pending_requests;
};

//==============================================================================
// Map from the robot instance to its proposed assignment of tasks
using TaskAssignments = std::unordered_map<
  RobotContextPtr,
  std::vector<rmf_task::TaskPlanner::Assignment>>;

// Forward declaration of a task allocation job
class AllocateTasks;

//==============================================================================
class FleetUpdateHandle::Implementation
{
public:

  std::weak_ptr<FleetUpdateHandle> weak_self;
  std::string name;
  SharedPlanner planner;
  std::shared_ptr<Node> node;
  rxcpp::schedulers::worker worker;
  std::shared_ptr<ParticipantFactory> writer;
  std::shared_ptr<const rmf_traffic::schedule::Mirror> mirror;
  std::shared_ptr<rmf_traffic_ros2::schedule::Negotiation> negotiation;
  std::optional<std::string> server_uri;

  std::shared_ptr<std::mutex> update_callback_mutex =
    std::make_shared<std::mutex>();
  std::function<void(const nlohmann::json&)> update_callback = nullptr;

  TaskActivation activation = TaskActivation();
  TaskDeserialization deserialization = TaskDeserialization();

  // LegacyTask planner params
  std::shared_ptr<rmf_task::CostCalculator> cost_calculator =
    rmf_task::BinaryPriorityScheme::make_cost_calculator();
  std::shared_ptr<rmf_task::Parameters> task_parameters = nullptr;
  std::shared_ptr<rmf_task::TaskPlanner> task_planner = nullptr;
  rmf_task::ConstRequestFactoryPtr idle_task = nullptr;

  rmf_utils::optional<rmf_traffic::Duration> default_maximum_delay =
    std::chrono::nanoseconds(std::chrono::seconds(10));
  rmf_utils::optional<rmf_traffic::Duration> retreat_to_charger_interval =
    std::chrono::nanoseconds(std::chrono::seconds(10));

  AcceptDeliveryRequest accept_delivery = nullptr;
  std::unordered_map<RobotContextPtr,
    std::shared_ptr<TaskManager>> task_managers = {};

  std::shared_ptr<rmf_websocket::BroadcastClient> broadcast_client = nullptr;

  using FleetStateUpdateMsg = std_msgs::msg::String;
  rclcpp::Publisher<FleetStateUpdateMsg>::SharedPtr fleet_state_update_pub =
    nullptr;

  using FleetLogUpdateMsg = std_msgs::msg::String;
  rclcpp::Publisher<FleetLogUpdateMsg>::SharedPtr fleet_log_update_pub =
    nullptr;

  // Map uri to schema for validator loader function
  std::unordered_map<std::string, nlohmann::json> schema_dictionary = {};

  rclcpp::Publisher<rmf_fleet_msgs::msg::FleetState>::SharedPtr
    fleet_state_pub = nullptr;
  rclcpp::TimerBase::SharedPtr fleet_state_topic_publish_timer = nullptr;
  rclcpp::TimerBase::SharedPtr fleet_state_update_timer = nullptr;
  rclcpp::TimerBase::SharedPtr memory_trim_timer = nullptr;

  rxcpp::subscription emergency_sub = {};
  rxcpp::subscription target_emergency_sub = {};
  rxcpp::subjects::subject<bool> emergency_publisher = {};
  rxcpp::observable<bool> emergency_obs = {};
  bool emergency_active = false;
  // When an emergency (fire alarm) is active, this map says which level each
  // lift will "home" to (if any).
  std::unordered_map<std::string, std::string> emergency_level_for_lift = {};
  SharedPlanner emergency_planner = nullptr;

  rclcpp::Subscription<rmf_fleet_msgs::msg::ChargingAssignments>::SharedPtr
    charging_assignments_sub = nullptr;

  rclcpp::Subscription<rmf_zone_msgs::msg::ZoneState>::SharedPtr
    zone_state_sub = nullptr;

  // Metres past the zone edge a robot must be before the sweep releases it.
  static constexpr double zone_release_margin = 0.5;

  rclcpp::TimerBase::SharedPtr zone_release_sweep_timer = nullptr;
  using ChargingAssignments = rmf_fleet_msgs::msg::ChargingAssignments;
  using ChargingAssignment = rmf_fleet_msgs::msg::ChargingAssignment;
  // Keep track of charging assignments for robots that have not been registered
  // yet.
  std::unordered_map<std::string, ChargingAssignment>
  unregistered_charging_assignments = {};

  using DockParamMap =
    std::unordered_map<
    std::string,
    rmf_fleet_msgs::msg::DockParameter
    >;

  using ConstDockParamsPtr = std::shared_ptr<const DockParamMap>;

  // Map of dock name to dock parameters
  std::shared_ptr<DockParamMap> dock_param_map =
    std::make_shared<DockParamMap>();

  // TODO Support for various charging configurations
  std::unordered_set<std::size_t> charging_waypoints = {};

  std::shared_ptr<rmf_task_ros2::bidding::AsyncBidder> bidder = nullptr;

  double current_assignment_cost = 0.0;
  // Map to store task id with assignments for BidNotice
  std::unordered_map<std::string, TaskAssignments> bid_notice_assignments = {};

  // This is checked before and after the task reassignment procedure to ensure
  // that no new task came in from the dispatcher while the reassignment was
  // being calculated.
  std::string last_bid_assignment = {};
  std::vector<rmf_task::ConstRequestPtr> unassigned_requests = {};
  rxcpp::schedulers::worker reassignment_worker = {};

  using BidNoticeMsg = rmf_task_msgs::msg::BidNotice;

  using DispatchCmdMsg = rmf_task_msgs::msg::DispatchCommand;
  using DispatchCommandSub = rclcpp::Subscription<DispatchCmdMsg>::SharedPtr;
  DispatchCommandSub dispatch_command_sub = nullptr;

  using DispatchAck = rmf_task_msgs::msg::DispatchAck;
  using DispatchAckPub = rclcpp::Publisher<DispatchAck>::SharedPtr;
  DispatchAckPub dispatch_ack_pub = nullptr;

  using DockSummary = rmf_fleet_msgs::msg::DockSummary;
  using DockSummarySub = rclcpp::Subscription<DockSummary>::SharedPtr;
  DockSummarySub dock_summary_sub = nullptr;

  using GraphMsg = rmf_building_map_msgs::msg::Graph;
  rclcpp::Publisher<GraphMsg>::SharedPtr nav_graph_pub = nullptr;

  mutable rmf_task::Log::Reader log_reader = {};

  using LaneStates = rmf_fleet_msgs::msg::LaneStates;
  rclcpp::Publisher<LaneStates>::SharedPtr lane_states_pub = nullptr;
  std::unordered_map<std::size_t, double> speed_limited_lanes = {};
  std::unordered_set<std::size_t> closed_lanes = {};

  // Per-robot closures, kept apart from closed_lanes
  using RobotLaneRequest = rmf_fleet_msgs::msg::RobotLaneRequest;
  
  rclcpp::Subscription<RobotLaneRequest>::SharedPtr robot_lane_request_sub =
    nullptr;
  std::unordered_map<std::string, std::set<std::size_t>> robot_closed_lanes =
  {};

  // Each robot's planners: the fleet's, or its own if it has closures
  struct RobotPlanners
  {
    SharedPlanner planner;
    SharedPlanner emergency_planner;
  };
  std::unordered_map<std::string, RobotPlanners> robot_planners = {};

  std::shared_ptr<AllocateTasks> calculate_bid = nullptr;
  rmf_rxcpp::subscription_guard calculate_bid_subscription = {};

  rclcpp::TimerBase::SharedPtr memory_utilization_timer = nullptr;
  std::optional<std::size_t> planner_cache_reset_size = std::nullopt;

  template<typename... Args>
  static std::shared_ptr<FleetUpdateHandle> make(Args&&... args)
  {
    auto handle = std::shared_ptr<FleetUpdateHandle>(new FleetUpdateHandle);
    handle->_pimpl = rmf_utils::make_unique_impl<Implementation>(
      Implementation{handle, std::forward<Args>(args)...});

    handle->_pimpl->reassignment_worker =
      rxcpp::schedulers::make_event_loop().create_worker();

    handle->_pimpl->add_standard_tasks();

    handle->_pimpl->emergency_obs =
      handle->_pimpl->emergency_publisher.get_observable();
    handle->_pimpl->emergency_sub = handle->_pimpl->node->emergency_notice()
      .observe_on(rxcpp::identity_same_worker(handle->_pimpl->worker))
      .subscribe(
      [w = handle->weak_from_this()](const auto& msg)
      {
        if (const auto self = w.lock())
        {
          RCLCPP_WARN_ONCE(
            self->_pimpl->node->get_logger(),
            "This topic is getting deprecated soon. Please use the topic 'emergency_signal instead.");
          self->_pimpl->handle_emergency(msg->data);
        }
      });
    handle->_pimpl->target_emergency_sub =
      handle->_pimpl->node->target_emergency_notice()
      .observe_on(rxcpp::identity_same_worker(handle->_pimpl->worker))
      .subscribe(
      [w = handle->weak_from_this()](const auto& msg)
      {
        if (const auto self = w.lock())
        {
          self->_pimpl->handle_target_emergency(msg);
        }
      });

    handle->_pimpl->emergency_planner =
      std::make_shared<std::shared_ptr<const rmf_traffic::agv::Planner>>(nullptr);

    // TODO(MXG): This is a very crude implementation. We create a dummy set of
    // task planner parameters to stand in until the user sets the task planner
    // parameters. We'll distribute this shared_ptr to the robot contexts and
    // update it with the proper values once they're available.
    //
    // Note that we also need to manually update the traffic planner when it
    // changes.
    handle->_pimpl->task_parameters =
      std::make_shared<rmf_task::Parameters>(
      *handle->_pimpl->planner,
      *rmf_battery::agv::BatterySystem::make(1.0, 1.0, 1.0),
      nullptr, nullptr, nullptr);

    handle->_pimpl->fleet_state_pub = handle->_pimpl->node->fleet_state();

    // Sometimes difficult negotiations end up seizing an exceedingly large
    // amount of RAM. This function is used to allow the operating system
    // to take that RAM back after it's no longer needed. This is mostly
    // superficial, but it helps us know that the fleet adapter isn't leaking
    // huge amounts of memory.
    //
    // TODO(MXG): Remove this when the planner has been made more
    // memory-efficient.
    handle->_pimpl->memory_trim_timer = handle->_pimpl->node->create_wall_timer(
      std::chrono::minutes(5), []()
      {
#ifdef __GLIBC__
        malloc_trim(0);
#endif
      });

    // Zone booking release sweep.
    handle->_pimpl->zone_release_sweep_timer =
      handle->_pimpl->node->create_wall_timer(
      std::chrono::seconds(2), [w = handle->weak_from_this()]()
      {
        const auto self = w.lock();
        if (!self)
          return;

        for (const auto& [context, _] : self->_pimpl->task_managers)
        {
          if (!context)
            continue;

          if (!context->has_zone_bookings())
            continue;

          const auto& graph = context->navigation_graph();

          Eigen::Vector2d robot_xy;
          std::string robot_map;
          try
          {
            const Eigen::Vector3d p = context->position();
            robot_xy = p.block<2, 1>(0, 0);
            robot_map = context->map();
          }
          catch (const std::exception& e)
          {
            RCLCPP_DEBUG(
              self->_pimpl->node->get_logger(),
              "Zone release sweep skipping [%s/%s]: %s",
              context->group().c_str(), context->name().c_str(), e.what());
            continue;
          }

          std::vector<std::string> to_release;

          context->for_each_releasable_booking(
            [&, context = context](const RobotContext::ZoneBooking& booking)
            {
              const auto zone = graph.find_known_zone(booking.zone_name);
              if (!zone)
              {
                // The zone is no longer in the graph. Nothing can ever
                // release this booking on geometry, so release it here.
                RCLCPP_WARN(
                  self->_pimpl->node->get_logger(),
                  "Releasing booking for [%s/%s] in zone [%s]: that zone is "
                  "no longer in the navigation graph",
                  context->group().c_str(), context->name().c_str(),
                  booking.zone_name.c_str());
                to_release.push_back(booking.zone_name);
                return;
              }

              const bool inside =
                robot_map == zone->map()
                && is_inside_zone(
                  robot_xy,
                  zone->location(),
                  zone->orientation(),
                  zone->dimensions(),
                  zone_release_margin);

              if (!inside)
                to_release.push_back(booking.zone_name);
            });

          for (const auto& zone_name : to_release)
          {
            RCLCPP_INFO(
              self->_pimpl->node->get_logger(),
              "Zone release sweep: [%s/%s] left zone [%s] without an exit "
              "event, releasing its booking",
              context->group().c_str(), context->name().c_str(),
              zone_name.c_str());

            context->clear_zone_booking(
              zone_name, RobotContext::ZoneTicketDisposal::HandBack);

            // The handback above only forgets the ticket, so this is the
            // only thing that tells the manager the robot has gone.
            context->node()->zone_request()->publish(
              phases::make_zone_exit_request(
                context->group(), context->name(), zone_name));
          }
        }
      });

    // Create subs and pubs for bidding
    auto transient_qos = rclcpp::QoS(10).transient_local();
    auto reliable_transient_qos =
      rclcpp::ServicesQoS().keep_last(20).transient_local();

    // The subscription can publish an ack as soon as it receives a retained
    // transient-local command, so create the publisher first.
    handle->_pimpl->dispatch_ack_pub =
      handle->_pimpl->node->create_publisher<DispatchAck>(
      DispatchAckTopicName, reliable_transient_qos);

    // Subscribe DispatchCommand
    handle->_pimpl->dispatch_command_sub =
      handle->_pimpl->node->create_subscription<DispatchCmdMsg>(
      DispatchRequestTopicName,
      reliable_transient_qos,
      [w = handle->weak_from_this()](const DispatchCmdMsg::SharedPtr msg)
      {
        if (const auto self = w.lock())
          self->_pimpl->dispatch_command_cb(msg);
      });

    // Make a dispatch bidder
    handle->_pimpl->bidder = rmf_task_ros2::bidding::AsyncBidder::make(
      handle->_pimpl->node,
      [w = handle->weak_from_this()](
        const auto& msg, auto respond)
      {
        if (const auto self = w.lock())
          self->_pimpl->bid_notice_cb(msg, std::move(respond));
      });

    // Publisher for navigation graph
    handle->_pimpl->nav_graph_pub =
      handle->_pimpl->node->create_publisher<GraphMsg>(
      NavGraphTopicName, transient_qos);
    handle->_pimpl->publish_nav_graph();

    // Subscribe DockSummary
    handle->_pimpl->dock_summary_sub =
      handle->_pimpl->node->create_subscription<DockSummary>(
      DockSummaryTopicName,
      transient_qos,
      [w = handle->weak_from_this()](const DockSummary::SharedPtr msg)
      {
        if (const auto self = w.lock())
          self->_pimpl->dock_summary_cb(msg);
      });

    // Publish LaneStates
    handle->_pimpl->lane_states_pub =
      handle->_pimpl->node->create_publisher<LaneStates>(
      LaneStatesTopicName,
      transient_qos);
    handle->_pimpl->publish_lane_states();

    // Per-robot lane closures from the lane closure supervisor
    handle->_pimpl->robot_lane_request_sub =
      handle->_pimpl->node->create_subscription<RobotLaneRequest>(
      RobotLaneClosureRequestTopicName,
      rclcpp::SystemDefaultsQoS().reliable().keep_last(100)
      .durability_volatile(),
      [w = handle->weak_from_this()](RobotLaneRequest::SharedPtr msg)
      {
        const auto self = w.lock();
        if (!self)
          return;

        self->_pimpl->worker.schedule(
          [w, msg](const auto&)
          {
            if (const auto self = w.lock())
              self->_pimpl->robot_lane_request_cb(*msg);
          });
      });

    // Populate charging waypoints
    const auto& graph = (*handle->_pimpl->planner)->get_configuration().graph();
    for (std::size_t i = 0; i < graph.num_waypoints(); ++i)
    {
      if (graph.get_waypoint(i).is_charger())
        handle->_pimpl->charging_waypoints.insert(i);
    }

    // Initialize schema dictionary
    const std::vector<nlohmann::json> schemas = {
      rmf_api_msgs::schemas::fleet_state_update,
      rmf_api_msgs::schemas::fleet_state,
      rmf_api_msgs::schemas::robot_state,
      rmf_api_msgs::schemas::location_2D,
      rmf_api_msgs::schemas::fleet_log,
      rmf_api_msgs::schemas::log_entry,
      rmf_api_msgs::schemas::commission,
    };

    for (const auto& schema : schemas)
    {
      const auto json_uri = nlohmann::json_uri{schema["$id"]};
      handle->_pimpl->schema_dictionary.insert({json_uri.url(), schema});
    }

    // Start the BroadcastClient
    if (handle->_pimpl->server_uri.has_value())
    {
      handle->_pimpl->broadcast_client = rmf_websocket::BroadcastClient::make(
        handle->_pimpl->server_uri.value(),
        handle->_pimpl->node,
        [handle]()
        {
          std::vector<nlohmann::json> task_logs;
          for (const auto& [conext, mgr] : handle->_pimpl->task_managers)
          {
            // Publish all task logs to the server
            task_logs.push_back(mgr->task_log_updates());
          }
          return task_logs;
        });
    }

    handle->_pimpl->fleet_state_update_pub =
      handle->_pimpl->node->create_publisher<FleetStateUpdateMsg>(
      FleetStateUpdateTopicName, reliable_transient_qos.keep_last(10));
    handle->_pimpl->fleet_log_update_pub =
      handle->_pimpl->node->create_publisher<FleetLogUpdateMsg>(
      FleetLogUpdateTopicName, reliable_transient_qos.keep_last(100));

    handle->fleet_state_topic_publish_period(std::chrono::seconds(1));
    handle->fleet_state_update_period(std::chrono::seconds(1));

    // Add PerformAction event to deserialization
    auto validator = handle->_pimpl->deserialization.make_validator_shared(
      schemas::event_description__perform_action);

    const auto deserializer =
      [
      validator,
      place = handle->_pimpl->deserialization.place,
      consider_actions = handle->_pimpl->deserialization.consider_actions
      ](const nlohmann::json& msg) -> DeserializedEvent
      {
        try
        {
          validator->validate(msg);
          const std::string& category = msg["category"].get<std::string>();
          const auto consider_action_it = consider_actions->find(category);
          if (consider_action_it == consider_actions->end())
          {
            return {nullptr, {"Fleet not configured to perform this action"}};
          }
          Confirmation confirm;
          const auto& consider = consider_action_it->second;
          consider(msg, confirm);
          if (!confirm.is_accepted())
          {
            return {nullptr, confirm.errors()};
          }

          const nlohmann::json desc = msg["description"];
          rmf_traffic::Duration duration_estimate = rmf_traffic::Duration(0);
          bool use_tool_sink = false;
          std::optional<rmf_traffic::agv::Planner::Goal> finish_location =
            std::nullopt;
          auto it = msg.find("unix_millis_action_duration_estimate");
          if (it != msg.end())
          {
            duration_estimate =
              rmf_traffic::Duration(
              std::chrono::milliseconds(it->get<uint64_t>()));
          }
          it = msg.find("use_tool_sink");
          if (it != msg.end())
          {
            use_tool_sink = it->get<bool>();
          }
          it = msg.find("expected_finish_location");
          if (it != msg.end())
          {
            auto deser_place =
              place(msg["expected_finish_location"]);
            if (!deser_place.description.has_value())
            {
              return {nullptr, deser_place.errors};
            }
            finish_location = deser_place.description.value();
          }

          const auto description =
            rmf_task_sequence::events::PerformAction::Description::make(
            category,
            desc,
            duration_estimate,
            use_tool_sink,
            finish_location);

          std::vector<std::string> errors = {};
          return {description, errors};
        }
        catch (const std::exception& e)
        {
          return {nullptr, {e.what()}};
        }
      };

    handle->_pimpl->charging_assignments_sub =
      handle->_pimpl->node->create_subscription<
      rmf_fleet_msgs::msg::ChargingAssignments>(
      ChargingAssignmentsTopicName,
      reliable_transient_qos,
      [w = handle->weak_from_this()](const ChargingAssignments& assignments)
      {
        if (const auto self = w.lock())
          self->_pimpl->update_charging_assignments(assignments);
      });

    handle->_pimpl->zone_state_sub =
      handle->_pimpl->node->create_subscription<
      rmf_zone_msgs::msg::ZoneState>(
      ZoneStateTopicName,
      rclcpp::QoS(10).transient_local().reliable(),
      [w = handle->weak_from_this()](
        const rmf_zone_msgs::msg::ZoneState::SharedPtr msg)
      {
        const auto self = w.lock();
        if (!self)
          return;

        // Keep each booking's request_id current.
        for (const auto& booking : msg->bookings)
        {
          for (const auto& [context, _] : self->_pimpl->task_managers)
          {
            if (context->name() != booking.robot_name
              || context->group() != booking.fleet_name)
              continue;

            // The const binds the pointer, not the booking it points at.
            const auto held = context->zone_booking(booking.zone_name);
            if (held
              && held->waypoint_name == booking.assigned_waypoint_name)
            {
              held->granted_under_request_id = booking.request_id;
            }
            break;
          }
        }

        using Response = rmf_zone_msgs::msg::ZoneResponse;
        for (const auto& response : msg->responses)
        {
          if (response.status != Response::REVOKED)
            continue;

          for (const auto& [context, _] : self->_pimpl->task_managers)
          {
            if (context->name() != response.robot_name
              || context->group() != response.fleet_name)
              continue;

            // A revocation can arrive late, after the robot has been
            // re-granted the same vertex. Only the id tells the two apart.
            const auto booking = context->zone_booking(response.zone_name);
            if (!booking
              || booking->granted_under_request_id != response.request_id)
            {
              RCLCPP_DEBUG(context->node()->get_logger(),
                "Ignoring stale revocation for [%s] at [%s] in zone [%s]: "
                "request [%s] is not the one the current booking was granted "
                "under [%s]",
                response.robot_name.c_str(),
                response.assigned_waypoint_name.c_str(),
                response.zone_name.c_str(),
                response.request_id.c_str(),
                booking
                  ? booking->granted_under_request_id.c_str() : "<none>");
              break;
            }

            RCLCPP_WARN(context->node()->get_logger(),
              "Zone booking revoked for [%s] at waypoint [%s] in zone [%s]: "
              "%s",
              response.robot_name.c_str(),
              response.assigned_waypoint_name.c_str(),
              response.zone_name.c_str(),
              response.reason.c_str());

            context->clear_zone_booking(
              response.zone_name, RobotContext::ZoneTicketDisposal::Release);
            break;
          }
        }
      });

    handle->_pimpl->deserialization.event->add(
      "perform_action", validator, deserializer);

    handle->_pimpl->memory_utilization_timer =
      handle->_pimpl->node->create_wall_timer(
      std::chrono::minutes(5), [w = handle->weak_from_this()]()
      {
        const auto self = w.lock();
        if (!self)
          return;

        const auto& planner = *self->_pimpl->planner;
        const auto audit = planner->cache_audit();
        std::stringstream ss;
        ss << audit;
        RCLCPP_INFO(
          self->_pimpl->node->get_logger(),
          "%s",
          ss.str().c_str());

        const std::optional<std::size_t> reset_size =
          self->_pimpl->planner_cache_reset_size;
        if (reset_size.has_value())
        {

          const std::size_t cache_size_sum = audit.differential_drive_planner_cache_size()
            + audit.shortest_path_cache_size()
            + audit.euclidean_heuristic_cache_size();

          if (cache_size_sum > *reset_size)
          {
            RCLCPP_INFO(
              self->_pimpl->node->get_logger(),
              "Resetting planner cache since it exceeded size limit of %zu",
              *reset_size);
            planner->clear_differential_drive_cache();
            planner->clear_inner_cache();
          }

          // Planners of robots with their own closures
          for (const auto& [_, slots] : self->_pimpl->robot_planners)
          {
            const auto& robot_planner = *slots.planner;
            if (!robot_planner || robot_planner == planner)
              continue;

            const auto robot_audit = robot_planner->cache_audit();
            const std::size_t robot_sum =
            robot_audit.differential_drive_planner_cache_size()
            + robot_audit.shortest_path_cache_size()
            + robot_audit.euclidean_heuristic_cache_size();
            if (robot_sum > *reset_size)
            {
              robot_planner->clear_differential_drive_cache();
              robot_planner->clear_inner_cache();
            }
          }
        }
      });

    return handle;
  }

  static Implementation& get(FleetUpdateHandle& handle)
  {
    return *handle._pimpl;
  }

  static const Implementation& get(const FleetUpdateHandle& handle)
  {
    return *handle._pimpl;
  }

  void publish_nav_graph() const;

  void dock_summary_cb(const DockSummary::SharedPtr& msg);

  void bid_notice_cb(
    const BidNoticeMsg& msg,
    rmf_task_ros2::bidding::AsyncBidder::Respond respond);

  void dispatch_command_cb(const DispatchCmdMsg::SharedPtr msg);

  double compute_cost(const TaskAssignments& assignments) const;

  std::optional<std::size_t> get_nearest_charger(
    const rmf_traffic::agv::Planner::Start& start);

  Expectations aggregate_expectations() const;

  /// Helper function to check if assignments are valid. An assignment set is
  /// invalid if one of the assignments has already begun execution.
  bool is_valid_assignments(
    TaskAssignments& assignments,
    std::string* report_error = nullptr) const;

  void reassign_dispatched_tasks(
    std::function<void()> on_success,
    // argument is a vector of error messages from the planner
    std::function<void(std::vector<std::string>)> on_failure);

  void publish_fleet_state_topic() const;

  void publish_lane_states() const;

  /// Apply a RobotLaneRequest for one of this fleet's robots
  void robot_lane_request_cb(const RobotLaneRequest& msg);

  /// Rebuild a robot's planners from the fleet's and its own closures
  void refresh_robot_planner(const std::string& robot_name);
  void refresh_robot_planners();

  void update_fleet() const;

  void update_fleet_state() const;
  void update_fleet_logs() const;
  void handle_emergency(const bool is_emergency);
  void handle_target_emergency(
    std::shared_ptr<rmf_fleet_msgs::msg::EmergencySignal> is_emergency);
  void update_emergency_planner();

  void update_charging_assignments(const ChargingAssignments& assignments);

  nlohmann::json_schema::json_validator make_validator(
    const nlohmann::json& schema) const;

  void add_standard_tasks();

  std::shared_ptr<rmf_task::Request> convert(
    const std::string& task_id,
    const nlohmann::json& request_msg,
    std::vector<std::string>& errors) const;
};

//==============================================================================
inline std::string make_error_str(
  uint64_t code, std::string category, std::string detail)
{
  nlohmann::json error;
  error["code"] = code;
  error["category"] = std::move(category);
  error["detail"] = std::move(detail);

  return error.dump();
}

} // namespace agv
} // namespace rmf_fleet_adapter

#endif // SRC__RMF_FLEET_ADAPTER__AGV__INTERNAL_FLEETUPDATEHANDLE_HPP
