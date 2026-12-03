#pragma once

#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <algorithm>
#include <string>

namespace px4_collision_assist
{

// This package is intentionally pinned to PX4/px4_msgs release/1.17.
// Failing these assertions means the workspace is using the wrong px4_msgs branch.
static_assert(
  px4_msgs::msg::VehicleLocalPosition::MESSAGE_VERSION == 1,
  "px4_collision_assist requires px4_msgs release/1.17: VehicleLocalPosition MESSAGE_VERSION must be 1");
static_assert(
  px4_msgs::msg::VehicleStatus::MESSAGE_VERSION == 1,
  "px4_collision_assist requires px4_msgs release/1.17: VehicleStatus MESSAGE_VERSION must be 1");
static_assert(
  px4_msgs::msg::VehicleOdometry::MESSAGE_VERSION == 0,
  "px4_collision_assist requires px4_msgs release/1.17: VehicleOdometry MESSAGE_VERSION must be 0");
static_assert(
  px4_msgs::msg::TrajectorySetpoint::MESSAGE_VERSION == 0,
  "px4_collision_assist requires px4_msgs release/1.17: TrajectorySetpoint MESSAGE_VERSION must be 0");
static_assert(
  px4_msgs::msg::VehicleCommand::MESSAGE_VERSION == 0,
  "px4_collision_assist requires px4_msgs release/1.17: VehicleCommand MESSAGE_VERSION must be 0");
static_assert(
  px4_msgs::msg::VehicleCommandAck::MESSAGE_VERSION == 0,
  "px4_collision_assist requires px4_msgs release/1.17: VehicleCommandAck MESSAGE_VERSION must be 0");

inline std::string normalize_px4_namespace(std::string ns)
{
  ns.erase(std::remove_if(ns.begin(), ns.end(), [](char c) { return c == ' '; }), ns.end());
  while (!ns.empty() && ns.front() == '/') {
    ns.erase(ns.begin());
  }
  while (!ns.empty() && ns.back() == '/') {
    ns.pop_back();
  }
  return ns;
}

inline std::string with_px4_namespace(const std::string & ns, const std::string & topic)
{
  const std::string clean = normalize_px4_namespace(ns);
  if (clean.empty()) {
    return topic;
  }
  return "/" + clean + topic;
}

template<typename MsgT>
inline std::string versioned_px4_topic(const std::string & ns, const std::string & base_topic)
{
  std::string topic = with_px4_namespace(ns, base_topic);
  if (MsgT::MESSAGE_VERSION != 0) {
    topic += "_v" + std::to_string(MsgT::MESSAGE_VERSION);
  }
  return topic;
}

inline std::string unversioned_px4_topic(const std::string & ns, const std::string & base_topic)
{
  return with_px4_namespace(ns, base_topic);
}

}  // namespace px4_collision_assist
