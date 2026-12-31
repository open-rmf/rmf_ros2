/*
 * Copyright (C) 2024 Open Source Robotics Foundation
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
#include "rclcpp/rclcpp.hpp"
#include <rclcpp/logging.hpp>

#include <rmf_building_map_msgs/msg/graph.hpp>
#include <rmf_reservation_msgs/msg/request_header.hpp>
#include <rmf_reservation_msgs/msg/release_request.hpp>
#include <rmf_reservation_msgs/msg/reservation_allocation.hpp>
#include <rmf_reservation_msgs/msg/ticket.hpp>
#include <rmf_reservation_msgs/msg/free_parking_spots.hpp>
#include <rmf_reservation_msgs/msg/flexible_time_request.hpp>
#include <rmf_reservation_msgs/msg/claim_request.hpp>
#include <rmf_fleet_adapter/StandardNames.hpp>

#include <sstream>
#include <unordered_map>
#include <vector>

using namespace rmf_fleet_adapter;
/// C++-isms
template<>
struct std::hash<rmf_reservation_msgs::msg::RequestHeader>
{
  std::size_t operator()(const rmf_reservation_msgs::msg::RequestHeader& header) const
  {
    using std::size_t;
    using std::hash;
    using std::string;


    return ((hash<string>()(header.robot_name)
      ^ (hash<string>()(header.fleet_name) << 1)) >> 1)
      ^ (hash<uint64_t>()(header.request_id) << 1);
  }
};


/// Ticket generation class for book keeping purposes. Will eventually overflow.
/// Ticket ids are mapped across multiple fleets.
class TicketStore
{

public:
  rmf_reservation_msgs::msg::Ticket get_new_ticket(
    const rmf_reservation_msgs::msg::RequestHeader& request_header)
  {
    rmf_reservation_msgs::msg::Ticket ticket;
    ticket.header = request_header;
    ticket.ticket_id = _next_ticket_id;

    _ticket_to_header.emplace(_next_ticket_id, request_header);
    _next_ticket_id++;
    return ticket;
  }

  rmf_reservation_msgs::msg::Ticket get_existing_ticket(const std::size_t index)
  {
    rmf_reservation_msgs::msg::Ticket ticket;
    ticket.ticket_id = index;
    auto res = _ticket_to_header.find(index);
    if (res != _ticket_to_header.end())
      ticket.header = _ticket_to_header[index];
    return ticket;
  }

  std::string debug_ticket(const std::size_t index)
  {
    auto ticket = get_existing_ticket(index);
    std::stringstream ss;
    ss << ticket.header.fleet_name << "/" << ticket.header.robot_name
       << "(" << index << ")";
    return ss.str();
  }

  std::unordered_map<std::size_t,
    rmf_reservation_msgs::msg::RequestHeader> _ticket_to_header;
  std::size_t _next_ticket_id = 1;
};

struct LocationState
{
  std::optional<std::size_t> ticket;
};

struct LocationReq
{
  std::string location;
  double cost;

  bool operator<(const LocationReq& other) const
  {
    return cost < other.cost;
  }

  bool operator==(const LocationReq& other) const
  {
    return cost == other.cost && location == other.location;
  }
};


/// Implements a simple Mutex. Only one robot can claim a location at a time.
/// The current implementation is relatively simplistic and basically checks
/// if a location is occupied or not. A queuing system is in the works.
class CurrentState
{
public:
  /// Get list of free locations
  std::vector<std::string> free_locations() const
  {
    std::vector<std::string> locations;
    for (auto&[loc, state] : _current_location_reservations)
    {
      if (!state.ticket.has_value())
      {
        locations.push_back(loc);
      }
    }
    return locations;
  }

  void add_location(std::shared_ptr<rclcpp::Node> node, std::string location)
  {
    if (location.empty())
    {
      RCLCPP_ERROR(node->get_logger(),
        "Got an empty location name. Make sure all locations have names.");
      return;
    }
    if (_current_location_reservations.count(location) == 0)
    {
      _current_location_reservations.emplace(location,
        LocationState {std::nullopt});
    }
    else
    {

      RCLCPP_ERROR(node->get_logger(),
        "Got duplicate location: [%s]", location.c_str());
    }
  }

  /// Tries to greedily allocate the lowest cost free spot given a list of potential
  /// parking spots.
  /// \param[in] requests - Parking spot and cost of said parking spot.
  /// \param[in] ticket_id - Ticket which is being serviced.
  std::optional<std::size_t> allocate_lowest_cost_free_spot(
    std::shared_ptr<rclcpp::Node> node,
    std::vector<LocationReq> requests,
    const std::size_t ticket_id,
    TicketStore& ticket_store)
  {
    if (_ticket_to_location.count(ticket_id) != 0)
    {
      /// Release previous instance and reallocate ticket
      release(ticket_id);
    }

    std::unordered_map<std::string, std::size_t> positions;
    for (std::size_t i = 0; i < requests.size(); ++i)
    {
      positions[requests[i].location] = i;
    }

    auto request_ticket = ticket_store.get_existing_ticket(ticket_id);
    std::sort(requests.begin(), requests.end());
    for (std::size_t i = 0; i < requests.size(); i++)
    {
      auto parking = _current_location_reservations.find(requests[i].location);
      if (parking == _current_location_reservations.end())
      {
        // New parking spot not in list. Should be fine to occupy.
        _current_location_reservations[requests[i].location] =
          LocationState {ticket_id};
        _ticket_to_location.emplace(ticket_id, requests[i].location);
        return positions[requests[i].location];
      }
      else if (!parking->second.ticket.has_value())
      {
        // Existing parking spot.
        _current_location_reservations[requests[i].location].ticket = ticket_id;
        _ticket_to_location.emplace(ticket_id, requests[i].location);
        return positions[parking->first];
      }
    }

    // If there is no free spot found, check if the robot is already sitting on
    // one of the spot requested, re-allocate it
    for (auto& it : _current_location_reservations)
    {
      if (!it.second.ticket.has_value())
      {
        continue;
      }
      auto existing_ticket = ticket_store.get_existing_ticket(
        it.second.ticket.value());
      if (existing_ticket.header.fleet_name == request_ticket.header.fleet_name &&
          existing_ticket.header.robot_name == request_ticket.header.robot_name)
      {
        if (positions.find(it.first) == positions.end())
        {
          continue;
        }
        // Release the previous ticket for the same waitpoint and update with
        // the current ticket
        RCLCPP_INFO(node->get_logger(),
          "Robot [%s] is already sitting on waitspot [%s], re-allocating it to "
          "the same robot. Replacing ticket %lu with ticket %lu.",
          request_ticket.header.robot_name.c_str(),
          it.first.c_str(),
          existing_ticket.ticket_id,
          ticket_id);
        release(it.second.ticket.value());
        it.second.ticket = ticket_id;
        _ticket_to_location.emplace(ticket_id, it.first);
        return positions[it.first];
      }
    }

    std::stringstream str;
    str << "Could not find a free space from any of: ";
    for (auto c: requests)
    {
      str << c.location << ", ";
    }
    RCLCPP_ERROR(node->get_logger(),
        "%s", str.str().c_str());
    return std::nullopt;
  }

  std::optional<std::string> release(const std::size_t ticket_id)
  {
    auto _ticket = _ticket_to_location.find(ticket_id);
    if (_ticket == _ticket_to_location.end())
    {
      return std::nullopt;
    }
    auto location = _ticket->second;
    _current_location_reservations[location].ticket = std::nullopt;
    _ticket_to_location.erase(_ticket);
    return {location};
  }

private:
  std::unordered_map<std::string, LocationState> _current_location_reservations;
  std::unordered_map<std::size_t, std::string> _ticket_to_location;
};


/// A queue that allows removal of an item based on its value.
template<typename T>
class ItemQueue
{
public:
  /// Adds an item to the queue.
  /// Time complexity: O(1)
  void add(T item)
  {
    // Don't add the same item to the queue twice.
    auto index = item_to_index.find(item);
    if (index != item_to_index.end())
    {
      return;
    }
    // index stores the order of the item in the queue.
    index_to_item[curr_index] = item;
    item_to_index[item] = curr_index;
    indices.insert(curr_index);
    curr_index++;
  }

  // Removes the item from the queue
  // Log(n)
  void remove_item(T item)
  {
    auto index = item_to_index.find(item);
    if (index == item_to_index.end())
    {
      return;
    }
    auto idx = index->second;
    item_to_index.erase(item);
    index_to_item.erase(idx);
    indices.erase(idx);
  }

  // Gives the most recent item in the queue.
  // Returns nullopt if the queue is empty.
  std::optional<T> front()
  {
    auto it = indices.begin();
    if (it == indices.end())
    {
      return std::nullopt;
    }
    return index_to_item[*it];
  }

  std::size_t curr_index = 0;

  std::unordered_map<std::size_t, T> index_to_item;
  std::unordered_map<T, std::size_t> item_to_index;
  std::set<std::size_t> indices;
};

/// This class enqueues items based on how old a request is.
/// The basic idea is that we maintain a queue for every resource. As requests
/// come in we simultaneously add them to every queue which can be serviced.
/// Once a resource becomes free we call `service_next_in_queue` for said resource.
/// When we service the next item in the queue we remove it from all other queues.
/// We essentially use this to reconstruct a waitgraph that we free when an item is
/// released.
class ServiceQueueManager
{
  std::unordered_map<std::string,
    ItemQueue<std::size_t>> resource_queues;
public:
  /// Service
  std::optional<std::size_t> service_next_in_queue(const std::string& resource)
  {
    auto item = resource_queues[resource].front();
    if (!item.has_value())
    {
      return std::nullopt;
    }

    remove_ticket(item.value());
    return item;
  }

  void add_to_queue(
    std::size_t ticket, std::vector<std::string>& resources)
  {
    for (auto resource: resources)
    {
      resource_queues[resource].add(ticket);
    }
  }

  void remove_ticket(std::size_t ticket)
  {
    for (auto& [_, resource_queue]: resource_queues)
    {
      resource_queue.remove_item(ticket);
    }
  }
};

using namespace std::chrono_literals;

class ReservationNode : public rclcpp::Node
{
public:
  ReservationNode()
  : Node("rmf_reservation_node")
  {

    rclcpp::QoS qos(10);
    qos = qos.reliable();
    qos = qos.keep_last(10);
    qos = qos.transient_local();

    request_subscription_ =
      this->create_subscription<rmf_reservation_msgs::msg::FlexibleTimeRequest>(
        ReservationRequestTopicName, qos,
        std::bind(&ReservationNode::on_request, this,
        std::placeholders::_1));
    claim_subscription_ =
      this->create_subscription<rmf_reservation_msgs::msg::ClaimRequest>(
        ReservationClaimTopicName, qos,
        std::bind(&ReservationNode::claim_request, this,
        std::placeholders::_1));
    release_subscription_ =
      this->create_subscription<rmf_reservation_msgs::msg::ReleaseRequest>(
        ReservationReleaseTopicName, qos,
        std::bind(&ReservationNode::release, this, std::placeholders::_1));
    graph_subscription_ =
      this->create_subscription<rmf_building_map_msgs::msg::Graph>(
        NavGraphTopicName, qos,
        std::bind(&ReservationNode::received_graph, this,
        std::placeholders::_1));

    ticket_pub_ = this->create_publisher<rmf_reservation_msgs::msg::Ticket>(
      ReservationResponseTopicName, qos);
    allocation_pub_ =
      this->create_publisher<rmf_reservation_msgs::msg::ReservationAllocation>(
      ReservationAllocationTopicName, qos);
    free_spot_pub_ =
      this->create_publisher<rmf_reservation_msgs::msg::FreeParkingSpots>(
      "/rmf/reservations/free_parking_spot", qos);

    timer_ =
      this->create_wall_timer(500ms,
        std::bind(&ReservationNode::publish_free_spots, this));
  }

private:
  void received_graph(
    const rmf_building_map_msgs::msg::Graph::ConstSharedPtr& graph_msg)
  {
    RCLCPP_INFO(this->get_logger(), "Got graph");
    for (std::size_t i = 0; i < graph_msg->vertices.size(); i++)
    {
      for (auto& param: graph_msg->vertices[i].params)
      {
        //TODO(arjoc) make this configure-able
        if (param.name == "is_parking_spot" && param.value_bool)
        {
          current_state_.add_location(shared_from_this(),
            graph_msg->vertices[i].name);
        }
      }
    }
  }
  void on_request(
    const rmf_reservation_msgs::msg::FlexibleTimeRequest::ConstSharedPtr& request)
  {

    std::vector<LocationReq> requests;

    for (auto alt: request->alternatives)
    {
      LocationReq request{
        alt.resource_name,
        alt.cost
      };

      requests.push_back(request);
    }

    auto ticket = ticket_store_.get_new_ticket(request->header);
    requests_[ticket.ticket_id] = requests;
    ticket_pub_->publish(ticket);
  }

  void claim_request(
    const rmf_reservation_msgs::msg::ClaimRequest::ConstSharedPtr& request)
  {
    // This logic is for the simplified queue-less version.
    std::vector<LocationReq> locations;
    std::vector<std::string> location_names;

    for (auto location_pref: requests_[request->ticket.ticket_id])
    {
      locations.push_back(location_pref);
      location_names.push_back(location_pref.location);
    }

    // Allocate the lowest cost free spot from list of intended final locations if possible
    auto result = current_state_.allocate_lowest_cost_free_spot(
        shared_from_this(),
        locations,
        request->ticket.ticket_id,
        ticket_store_);
    if (result.has_value())
    {
      rmf_reservation_msgs::msg::ReservationAllocation allocation;
      allocation.ticket = ticket_store_.get_existing_ticket(
        request->ticket.ticket_id);
      allocation.instruction_type =
        rmf_reservation_msgs::msg::ReservationAllocation::IMMEDIATELY_PROCEED;
      allocation.chosen_alternative = result.value();
      allocation.resource =
        requests_[request->ticket.ticket_id][result.value()].location;

      RCLCPP_DEBUG(this->get_logger(), "Allocating %s to %s with ticket %lu",
        allocation.resource.c_str(),
        ticket_store_.debug_ticket(request->ticket.ticket_id).c_str(),
        allocation.ticket.ticket_id);
      allocation_pub_->publish(allocation);
      return;
    }

    // If we can't proceed immediately add the ticket to a queue.
    std::stringstream ss;
    ss << "Could not immediately service " << request->ticket.ticket_id
      << " enqueing. Locations in ticket were:" << std::endl;
    for (std::size_t i = 0; i < requests_[request->ticket.ticket_id].size();
      i++)
    {
      ss << "\t- " << requests_[request->ticket.ticket_id][i].location.c_str() << std::endl;
    }

    RCLCPP_INFO(
      this->get_logger(), "%s", ss.str().c_str());
    queue_manager_.add_to_queue(request->ticket.ticket_id, location_names);

    // Allocate a waitpoint by preference as given by Fleet Adapter
    std::vector<LocationReq> wait_points;
    auto cost = 0.0;
    for (auto waitpoint_name: request->wait_points)
    {

      LocationReq request{
        waitpoint_name,
        cost
      };
      wait_points.push_back(request);
      cost += 1.0;
    }

    waitpoints_[request->ticket.ticket_id] = wait_points;
    auto waitpoint_result = current_state_.allocate_lowest_cost_free_spot(
      shared_from_this(),
      wait_points,
      request->ticket.ticket_id,
      ticket_store_);
    if (waitpoint_result.has_value())
    {
      rmf_reservation_msgs::msg::ReservationAllocation allocation;
      allocation.ticket = ticket_store_.get_existing_ticket(
        request->ticket.ticket_id);
      allocation.instruction_type =
        rmf_reservation_msgs::msg::ReservationAllocation::WAIT_IDENTIFIED;
      allocation.chosen_alternative = waitpoint_result.value();
      allocation.resource = wait_points[waitpoint_result.value()].location;
      RCLCPP_INFO(this->get_logger(), "Allocating %s as waitpoint to %s with ticket %lu",
        allocation.resource.c_str(),
        ticket_store_.debug_ticket(request->ticket.ticket_id).c_str(),
        allocation.ticket.ticket_id);
      allocation_pub_->publish(allocation);
    }
    else
    {
      RCLCPP_ERROR(
        this->get_logger(), "Could not allocate a waiting point for robots from %lu waitpoints",
        wait_points.size());
    }
  }

  void release(
    const rmf_reservation_msgs::msg::ReleaseRequest::ConstSharedPtr& request)
  {
    RCLCPP_DEBUG(
      this->get_logger(), "Releasing ticket for %s",
      ticket_store_.debug_ticket(request->ticket.ticket_id).c_str());
    auto ticket = request->ticket.ticket_id;
    queue_manager_.remove_ticket(ticket);
    auto previous_waiting_location = current_state_.release(ticket);
    if (!previous_waiting_location.has_value())
    {
      RCLCPP_ERROR(
        this->get_logger(), "Could not find ticket %lu. Something is wrong.",
        request->ticket.ticket_id);
      return;
    }
    RCLCPP_DEBUG(
      this->get_logger(), "Released ticket %lu, location %s is now free",
      request->ticket.ticket_id,
      previous_waiting_location->c_str());

    // Traverse waitgraph.
    while (auto next_ticket =
      queue_manager_.service_next_in_queue(previous_waiting_location.value()))
    {
      // Release the ticket
      previous_waiting_location = current_state_.release(next_ticket.value());
      if (!previous_waiting_location.has_value())
      {
        RCLCPP_ERROR(
          this->get_logger(),
          "Could not find ticket %lu while traversing wait graph. Something has gone wrong.",
          next_ticket.value());
        return;
      }

      auto result =
        current_state_.allocate_lowest_cost_free_spot(
          shared_from_this(),
          requests_[next_ticket.value()],
          next_ticket.value(),
          ticket_store_);
      RCLCPP_DEBUG(
        this->get_logger(), "Found next item %lu on queue %s",
        next_ticket.value(),
        previous_waiting_location.value().c_str());


      if (!result.has_value())
      {
        RCLCPP_ERROR(
          this->get_logger(),
          "Tried to service %lu. Apparently there was some inconsistency"
          " between the reservation node's state and the fleetadapter.",
          ticket);
        return;
      }
      rmf_reservation_msgs::msg::ReservationAllocation allocation;
      allocation.chosen_alternative = result.value();
      allocation.resource =
        requests_[next_ticket.value()][result.value()].location;
      allocation.ticket =
        ticket_store_.get_existing_ticket(next_ticket.value());
      allocation.instruction_type =
        rmf_reservation_msgs::msg::ReservationAllocation::IMMEDIATELY_PROCEED;
      RCLCPP_DEBUG(
        this->get_logger(), "Allocating %s to %s as a result of %s leaving",
        allocation.resource.c_str(),
        ticket_store_.debug_ticket(next_ticket.value()).c_str(),
        ticket_store_.debug_ticket(request->ticket.ticket_id).c_str());
      allocation_pub_->publish(allocation);
    }
    RCLCPP_DEBUG(
      this->get_logger(), "Queue is now empty %s",
      previous_waiting_location->c_str());
    return;
  }


  void publish_free_spots()
  {
    rmf_reservation_msgs::msg::FreeParkingSpots spots;
    spots.spots = current_state_.free_locations();

    free_spot_pub_->publish(spots);
  }

  rclcpp::Subscription<rmf_reservation_msgs::msg::FlexibleTimeRequest>::SharedPtr
    request_subscription_;
  rclcpp::Subscription<rmf_reservation_msgs::msg::ClaimRequest>::SharedPtr
    claim_subscription_;
  rclcpp::Subscription<rmf_reservation_msgs::msg::ReleaseRequest>::SharedPtr
    release_subscription_;
  rclcpp::Subscription<rmf_building_map_msgs::msg::Graph>::SharedPtr
    graph_subscription_;

  rclcpp::Publisher<rmf_reservation_msgs::msg::Ticket>::SharedPtr ticket_pub_;
  rclcpp::Publisher<rmf_reservation_msgs::msg::ReservationAllocation>::SharedPtr
    allocation_pub_;
  rclcpp::Publisher<rmf_reservation_msgs::msg::FreeParkingSpots>::SharedPtr
    free_spot_pub_;

  std::unordered_map<std::size_t, std::vector<LocationReq>> requests_;
  std::unordered_map<std::size_t, std::vector<LocationReq>> waitpoints_;
  TicketStore ticket_store_;
  CurrentState current_state_;
  ServiceQueueManager queue_manager_;

  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, const char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ReservationNode>());
  rclcpp::shutdown();
  return 0;
}
