#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/empty.hpp>
#include <traj_utils/msg/bspline.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "px4_slam_ego_bridge/px4_topics.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

using namespace std::chrono_literals;

static_assert(px4_msgs::msg::VehicleStatus::MESSAGE_VERSION == 1,
  "PX4 v1.17 / px4_msgs release/1.17 is required");
static_assert(px4_msgs::msg::VehicleLocalPosition::MESSAGE_VERSION == 1,
  "PX4 v1.17 / px4_msgs release/1.17 is required");

class EgoOffboardTracker : public rclcpp::Node
{
#ifdef INSPECTION_SCENE_REGRESSION
  friend class SceneGateRegression;
#endif
public:
  explicit EgoOffboardTracker(const rclcpp::NodeOptions &options=rclcpp::NodeOptions()) : Node("ego_offboard_tracker",options)
  {
    px4_namespace_ = declare_parameter<std::string>("px4_namespace", "");
    pos_cmd_topic_ = declare_parameter<std::string>("position_command_topic", "/drone_0_planning/pos_cmd");
    const auto bspline_topic = declare_parameter<std::string>("trajectory_topic", "");
    takeoff_height_ = declare_parameter<double>("takeoff_height", 2.5);
    takeoff_vmax_ = declare_parameter<double>("takeoff_vmax", 1.0);
    takeoff_kp_ = declare_parameter<double>("takeoff_kp", 1.0);
    ego_timeout_sec_ = declare_parameter<double>("ego_timeout_sec", 0.50);
    active_waypoint_topic_ = declare_parameter<std::string>("active_waypoint_topic", "/mission/active_waypoint");
    hold_at_mission_target_ = declare_parameter<bool>("hold_at_mission_target", true);
    prepare_sec_ = declare_parameter<double>("offboard_prepare_sec", 2.0);
    command_retry_sec_ = declare_parameter<double>("command_retry_sec", 1.0);
    position_timeout_sec_ = declare_parameter<double>("position_timeout_sec", 1.0);
    status_timeout_sec_ = declare_parameter<double>("status_timeout_sec", 3.0);
    planning_cloud_timeout_sec_ = declare_parameter<double>("planning_cloud_timeout_sec", 1.0);
    planning_ready_timeout_sec_ = declare_parameter<double>("planning_ready_timeout_sec", 1.0);
    // Standalone PositionCommand users retain the original interface. The supplied
    // navigation launches explicitly enable cloud monitoring for the complete stack.
    require_planning_cloud_ = declare_parameter<bool>("require_planning_cloud", false);
    require_scene_ready_=declare_parameter<bool>("require_scene_ready",false);
    const auto cloud_topic = declare_parameter<std::string>("planning_cloud_topic", "/ego/cloud_map");
    const auto ready_topic = declare_parameter<std::string>("planning_ready_topic", "/ego/planning_inputs_ready");
    for (double value : {position_timeout_sec_, status_timeout_sec_, ego_timeout_sec_,
        planning_cloud_timeout_sec_, planning_ready_timeout_sec_, prepare_sec_, command_retry_sec_}) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("Tracker timeouts and preparation/retry periods must be positive and finite");
      }
    }

    const auto offboard_topic = px4_slam_ego_bridge::unversioned_topic(px4_namespace_, "/fmu/in/offboard_control_mode");
    const auto trajectory_topic = px4_slam_ego_bridge::unversioned_topic(px4_namespace_, "/fmu/in/trajectory_setpoint");
    const auto command_topic = px4_slam_ego_bridge::unversioned_topic(px4_namespace_, "/fmu/in/vehicle_command");
    const auto status_topic = px4_slam_ego_bridge::versioned_topic<px4_msgs::msg::VehicleStatus>(px4_namespace_, "/fmu/out/vehicle_status");
    const auto local_topic = px4_slam_ego_bridge::versioned_topic<px4_msgs::msg::VehicleLocalPosition>(px4_namespace_, "/fmu/out/vehicle_local_position");
    px4_source_topics_={status_topic,local_topic};
    const auto ack_topic = px4_slam_ego_bridge::versioned_topic<px4_msgs::msg::VehicleCommandAck>(px4_namespace_, "/fmu/out/vehicle_command_ack");

    auto px4_qos = rclcpp::SensorDataQoS().keep_last(10);
    offboard_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(offboard_topic, px4_qos);
    traj_pub_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(trajectory_topic, px4_qos);
    cmd_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>(command_topic, px4_qos);
    status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      status_topic, px4_qos, std::bind(&EgoOffboardTracker::statusCb, this, std::placeholders::_1));
    local_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      local_topic, rclcpp::SensorDataQoS().keep_last(1), std::bind(&EgoOffboardTracker::localCb, this, std::placeholders::_1));
    ack_sub_ = create_subscription<px4_msgs::msg::VehicleCommandAck>(
      ack_topic, px4_qos, std::bind(&EgoOffboardTracker::ackCb, this, std::placeholders::_1));

    ego_cmd_sub_ = create_subscription<quadrotor_msgs::msg::PositionCommand>(
      pos_cmd_topic_, rclcpp::QoS(1).reliable(),
      std::bind(&EgoOffboardTracker::egoCmdCb, this, std::placeholders::_1));
    replan_pub_ = create_publisher<std_msgs::msg::UInt32>("/ego/replan_from_odometry", rclcpp::QoS(10).reliable());
    goal_retry_pub_ = create_publisher<std_msgs::msg::Empty>("/ego/goal_retry", rclcpp::QoS(10).reliable());
    if (!bspline_topic.empty()) {
      trajectory_sub_ = create_subscription<traj_utils::msg::Bspline>(bspline_topic, rclcpp::QoS(10).reliable(),
        std::bind(&EgoOffboardTracker::trajectoryCb, this, std::placeholders::_1));
    }

    auto latched = rclcpp::QoS(1).reliable().transient_local();
    ego_enable_pub_ = create_publisher<std_msgs::msg::Bool>("/ego/enabled", latched);
    landing_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/mission/landing_active", latched,
      std::bind(&EgoOffboardTracker::landingCb, this, std::placeholders::_1));
    hold_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/mission/inspection_hold", rclcpp::QoS(10).reliable(),
      std::bind(&EgoOffboardTracker::holdCb, this, std::placeholders::_1));
    active_waypoint_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      active_waypoint_topic_, latched,
      std::bind(&EgoOffboardTracker::activeWaypointCb, this, std::placeholders::_1));
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic, rclcpp::QoS(1).best_effort(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        if (msg && msg->header.frame_id == "ego_map") {
          have_planning_cloud_ = true;
          last_cloud_receipt_ns_ = receiptNow();
        }
      });
    planning_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      ready_topic, latched, [this](std_msgs::msg::Bool::SharedPtr msg) {
        if (!msg) return;
        have_planning_ready_ = true;
        planning_ready_ = msg->data;
        last_planning_ready_receipt_ns_ = receiptNow();
      });
    scene_ready_sub_=create_subscription<std_msgs::msg::Bool>("/inspection_scene/ready",rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg){
        // A delayed pre-reset "ready" cannot release the new reference epoch.
        if(scene_reset_pending_) {
          if(!msg->data)scene_reset_closed_=true;
          else if(!scene_reset_closed_)return;
          else scene_reset_pending_=false;
        }
        if(msg->data&&!scene_ready_)scene_open_ns_=receiptNow();
        scene_ready_=msg->data;last_scene_receipt_ns_=receiptNow();
      });

    state_ = State::PREPARE;
    state_enter_time_ = now();
    last_command_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    timer_ = create_wall_timer(20ms, std::bind(&EgoOffboardTracker::loop, this));
    publishEgoEnable(false);

    RCLCPP_WARN(get_logger(), "====================================================");
    RCLCPP_WARN(get_logger(), "EGO-Swarm -> PX4 v1.17 Offboard Tracker started");
    RCLCPP_INFO(get_logger(), "EGO command: %s", pos_cmd_topic_.c_str());
    RCLCPP_INFO(get_logger(), "State: PREPARE -> OFFBOARD -> ARM -> TAKEOFF -> WAIT_EGO -> MISSION -> LAND");
    RCLCPP_INFO(get_logger(), "EGO ENU -> PX4 NED: n=y, e=x, d=-z; yaw_ned=pi/2-yaw_enu");
    RCLCPP_WARN(get_logger(), "====================================================");
  }

private:
  enum class State {PREPARE, WAIT_OFFBOARD, WAIT_ARM, TAKEOFF, WAIT_EGO, MISSION, LANDING_REQUEST, LANDING_MONITOR, STOPPED};

  static float clampf(float v, float lo, float hi) { return std::max(lo, std::min(hi, v)); }

  static float wrapPi(float a)
  {
    return std::remainder(a, 6.28318530717958647692f);
  }

  uint64_t stampUs() const { return static_cast<uint64_t>(now().nanoseconds() / 1000ULL); }

  void statusCb(const px4_msgs::msg::VehicleStatus::SharedPtr msg)
  {
    if (!msg) return;
    have_status_ = true;
    last_status_receipt_ns_ = receiptNow();
    nav_state_ = msg->nav_state;
    arming_state_ = msg->arming_state;
    preflight_ok_ = msg->pre_flight_checks_pass;
    failsafe_ = msg->failsafe || msg->failsafe_and_user_took_over;
    if (msg->system_id != 0) system_id_ = msg->system_id;
    if (msg->component_id != 0) component_id_ = msg->component_id;
  }

  void localCb(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg)
  {
    if (!msg) return;
    last_position_receipt_ns_ = receiptNow();
    position_valid_ = msg->xy_valid && msg->z_valid && msg->v_xy_valid && msg->v_z_valid &&
      std::isfinite(msg->x) && std::isfinite(msg->y) && std::isfinite(msg->z) &&
      std::isfinite(msg->vx) && std::isfinite(msg->vy) && std::isfinite(msg->vz);
    if (!position_valid_) return;
    const bool xy_reset=have_local_reference_&&local_xy_reset_!=msg->xy_reset_counter;
    const bool z_reset=have_local_reference_&&local_z_reset_!=msg->z_reset_counter;
    const bool heading_reset=have_local_reference_&&local_heading_reset_!=msg->heading_reset_counter;
    if(require_scene_ready_&&(xy_reset||z_reset||heading_reset)) {
      // The scene owns whether this reset is recoverable. Stop using all old
      // coordinates immediately; a new false->true scene gate is mandatory.
      scene_reset_pending_=true;scene_reset_closed_=false;scene_ready_=false;
      publishEgoEnable(false);
      {std::lock_guard<std::mutex> lock(ego_mutex_);blockOldTrajectory();}
      waiting_hold_initialized_=false;waiting_braking_=false;waiting_stopped_since_ns_=-1;
      takeoff_stable_count_=0;
      if(takeoff_target_initialized_) {
        if(xy_reset&&std::isfinite(msg->delta_xy[0])&&std::isfinite(msg->delta_xy[1])) {
          takeoff_n_+=msg->delta_xy[0];takeoff_e_+=msg->delta_xy[1];
        }
        if(z_reset&&std::isfinite(msg->delta_z))takeoff_target_d_+=msg->delta_z;
      }
    }
    have_local_reference_=true;local_xy_reset_=msg->xy_reset_counter;
    local_z_reset_=msg->z_reset_counter;local_heading_reset_=msg->heading_reset_counter;
    n_ = msg->x; e_ = msg->y; d_ = msg->z;
    vn_ = msg->vx; ve_ = msg->vy; vd_ = msg->vz;
    pos_ready_ = true;
    const double speed = std::sqrt(vn_ * vn_ + ve_ * ve_ + vd_ * vd_);
    if (state_ == State::MISSION && speed > 0.3) {
      progress_direction_ = {vn_ / speed, ve_ / speed, vd_ / speed};
      have_progress_direction_ = true;
    }
  }

  void trajectoryCb(const traj_utils::msg::Bspline::SharedPtr msg)
  {
    if (!msg || msg->order != 3 || msg->pos_pts.size() < 6 ||
        msg->knots.size() != msg->pos_pts.size() + 4 || msg->traj_id <= 0 ||
        static_cast<uint64_t>(msg->traj_id) > std::numeric_limits<uint32_t>::max() ||
        msg->start_time.sec < 0 || msg->start_time.nanosec >= 1000000000U) return;
    for (size_t i = 0; i < msg->knots.size(); ++i) {
      if (!std::isfinite(msg->knots[i]) || (i && msg->knots[i] <= msg->knots[i - 1])) return;
    }
    const double duration = msg->knots[msg->pos_pts.size()] - msg->knots[3];
    if (!(duration > 0.0 && duration <= 3600.0)) return;
    const int64_t start = int64_t(msg->start_time.sec) * 1000000000LL + msg->start_time.nanosec;
    trajectory_times_.push_back({static_cast<uint32_t>(msg->traj_id), start + static_cast<int64_t>(duration * 1e9)});
    if (trajectory_times_.size() > 32) trajectory_times_.pop_front();
  }

  void ackCb(const px4_msgs::msg::VehicleCommandAck::SharedPtr msg)
  {
    if (!msg) return;
    if (msg->command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM ||
        msg->command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE ||
        msg->command == px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND) {
      RCLCPP_INFO(get_logger(), "PX4 ACK cmd=%u result=%u p1=%d p2=%d",
        msg->command, msg->result, msg->result_param1, msg->result_param2);
    }
  }

  void egoCmdCb(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg)
  {
    if (!msg) return;
    std::lock_guard<std::mutex> lock(ego_mutex_);
    const auto finite_vector = [](const auto & p) {
      const double limit = std::numeric_limits<float>::max();
      return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
        std::fabs(p.x) <= limit && std::fabs(p.y) <= limit && std::fabs(p.z) <= limit;
    };
    if ((!msg->header.frame_id.empty() && msg->header.frame_id != "ego_map") ||
        (msg->trajectory_flag != quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY &&
         msg->trajectory_flag != quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_COMPLETED) ||
        !finite_vector(msg->position) || !finite_vector(msg->velocity) || !finite_vector(msg->acceleration)) {
      have_ego_cmd_ = false;
      return;
    }
    if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000U) {
      have_ego_cmd_ = false;
      return;
    }
    const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
    if (stamp.nanoseconds() != 0) {
      const double age = (now() - stamp).seconds();
      if (age < -0.1 || age > ego_timeout_sec_) {
        have_ego_cmd_ = false;
        return;
      }
    }
    if (state_ == State::MISSION && have_ego_cmd_ && msg->trajectory_id < ego_cmd_.trajectory_id) return;
    // A queued READY packet must not revive a trajectory whose end was already
    // observed. A new trajectory ID (including a planner restart) can resume it.
    if (ego_trajectory_completed_ && msg->trajectory_id == completed_trajectory_id_ &&
        msg->trajectory_flag == quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY) return;
    const bool completed = msg->trajectory_flag ==
      quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_COMPLETED;
    if (completed && (!ego_trajectory_completed_ || completed_trajectory_id_ != msg->trajectory_id)) {
      completed_hold_initialized_ = false;
    }
    ego_trajectory_completed_ = completed;
    if (completed) completed_trajectory_id_ = msg->trajectory_id;
    ego_cmd_ = *msg;
    have_ego_cmd_ = true;
    last_ego_receipt_ns_ = receiptNow();
  }

  void landingCb(const std_msgs::msg::Bool::SharedPtr msg)
  {
    // Repeated supervisor messages must neither restart the landing state nor
    // revoke a landing already requested. Apply the request after ownership checks.
    if (state_ != State::STOPPED && msg && msg->data) landing_requested_ = true;
  }

  void activeWaypointCb(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!msg) return;
    if (!msg->header.frame_id.empty() && msg->header.frame_id != "ego_map") {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignore active waypoint in frame '%s'; expected ego_map",
        msg->header.frame_id.c_str());
      return;
    }
    const double ex = msg->pose.position.x;  // East
    const double ny = msg->pose.position.y;  // North
    const double uz = msg->pose.position.z;  // Up
    const double limit = std::numeric_limits<float>::max();
    if (!std::isfinite(ex) || !std::isfinite(ny) || !std::isfinite(uz) ||
        std::fabs(ex) > limit || std::fabs(ny) > limit || std::fabs(uz) > limit) return;

    // Mission target is canonical ENU; tracker uses PX4 local NED.
    active_target_n_ = static_cast<float>(ny);
    active_target_e_ = static_cast<float>(ex);
    active_target_d_ = static_cast<float>(-uz);
    have_active_target_ = true;
    last_active_target_ns_=receiptNow();
  }

  void holdCb(const std_msgs::msg::Bool::SharedPtr msg)
  {
    const bool new_hold = msg && msg->data;
    if (new_hold && !inspection_hold_ && pos_ready_) {
      if (hold_at_mission_target_ && have_active_target_) {
        hold_n_ = active_target_n_;
        hold_e_ = active_target_e_;
        hold_d_ = active_target_d_;
        RCLCPP_WARN(
          get_logger(),
          "Inspection HOLD uses mission target NED(%.2f %.2f %.2f)",
          hold_n_, hold_e_, hold_d_);
      } else {
        hold_n_ = n_; hold_e_ = e_; hold_d_ = d_;
        RCLCPP_WARN(
          get_logger(),
          "Inspection HOLD fallback uses current NED(%.2f %.2f %.2f)",
          hold_n_, hold_e_, hold_d_);
      }
      hold_initialized_ = true;
    }
    inspection_hold_ = new_hold;
  }

  void publishEgoEnable(bool enabled)
  {
    if (enabled == ego_enabled_published_ && ego_enable_initialized_) return;
    std_msgs::msg::Bool msg;
    msg.data = enabled;
    ego_enable_pub_->publish(msg);
    if (enabled) {
      last_goal_enable_receipt_ns_ = receiptNow();
      last_goal_retry_ns_ = receiptNow();
    }
    ego_enabled_published_ = enabled;
    ego_enable_initialized_ = true;
    RCLCPP_WARN(get_logger(), "EGO planner goal gate: %s", enabled ? "ENABLED" : "DISABLED");
  }

  void changeState(State s, const char * reason)
  {
    state_ = s;
    state_enter_time_ = now();
    RCLCPP_WARN(get_logger(), "EGO TRACKER STATE -> %d | %s", static_cast<int>(s), reason);
  }

  void publishModeVelocity()
  {
    px4_msgs::msg::OffboardControlMode m{};
    m.timestamp = stampUs();
    m.position = false; m.velocity = true; m.acceleration = false;
    m.attitude = false; m.body_rate = false; m.thrust_and_torque = false; m.direct_actuator = false;
    offboard_pub_->publish(m);
  }

  void publishModeTrajectory()
  {
    px4_msgs::msg::OffboardControlMode m{};
    m.timestamp = stampUs();
    m.position = true; m.velocity = true; m.acceleration = true;
    m.attitude = false; m.body_rate = false; m.thrust_and_torque = false; m.direct_actuator = false;
    offboard_pub_->publish(m);
  }

  void velocitySetpoint(float vn, float ve, float vd, float yaw = std::numeric_limits<float>::quiet_NaN())
  {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    px4_msgs::msg::TrajectorySetpoint sp{};
    sp.timestamp = stampUs();
    sp.position = {nan, nan, nan};
    sp.velocity = {vn, ve, vd};
    sp.acceleration = {nan, nan, nan};
    sp.jerk = {nan, nan, nan};
    sp.yaw = yaw;
    sp.yawspeed = nan;
    traj_pub_->publish(sp);
  }

  void positionHold(float n, float e, float d)
  {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    publishModeTrajectory();
    px4_msgs::msg::TrajectorySetpoint sp{};
    sp.timestamp = stampUs();
    sp.position = {n, e, d};
    sp.velocity = {0.0f, 0.0f, 0.0f};
    sp.acceleration = {nan, nan, nan};
    sp.jerk = {nan, nan, nan};
    sp.yaw = nan; sp.yawspeed = nan;
    traj_pub_->publish(sp);
  }

  void publishEgoSetpoint(const quadrotor_msgs::msg::PositionCommand & c)
  {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    publishModeTrajectory();
    px4_msgs::msg::TrajectorySetpoint sp{};
    sp.timestamp = stampUs();
    // EGO map/ENU -> PX4 local NED
    sp.position[0] = static_cast<float>(c.position.y);
    sp.position[1] = static_cast<float>(c.position.x);
    sp.position[2] = static_cast<float>(-c.position.z);
    sp.velocity[0] = static_cast<float>(c.velocity.y);
    sp.velocity[1] = static_cast<float>(c.velocity.x);
    sp.velocity[2] = static_cast<float>(-c.velocity.z);
    sp.acceleration[0] = static_cast<float>(c.acceleration.y);
    sp.acceleration[1] = static_cast<float>(c.acceleration.x);
    sp.acceleration[2] = static_cast<float>(-c.acceleration.z);
    sp.jerk = {nan, nan, nan};
    constexpr float HALF_PI = 1.57079632679489661923f;
    sp.yaw = std::isfinite(c.yaw) && std::fabs(c.yaw) <= std::numeric_limits<float>::max()
      ? wrapPi(HALF_PI - static_cast<float>(c.yaw)) : nan;
    sp.yawspeed = std::isfinite(c.yaw_dot) && std::fabs(c.yaw_dot) <= std::numeric_limits<float>::max()
      ? static_cast<float>(-c.yaw_dot) : nan;
    traj_pub_->publish(sp);
  }

  bool egoFresh() const
  {
    return have_ego_cmd_ && receiptFresh(last_ego_receipt_ns_, ego_timeout_sec_);
  }

  int64_t receiptNow() const { return steady_clock_.now().nanoseconds(); }

  bool receiptFresh(int64_t stamp, double timeout) const
  {
    const auto age = receiptNow() - stamp;
    return stamp >= 0 && age >= 0 && static_cast<double>(age) * 1e-9 <= timeout;
  }

  bool statusFresh() const
  {
    return have_status_ && receiptFresh(last_status_receipt_ns_, status_timeout_sec_);
  }

  bool positionFresh() const
  {
    return pos_ready_ && position_valid_ && receiptFresh(last_position_receipt_ns_, position_timeout_sec_);
  }

  bool planningFresh() const
  {
    if (require_planning_cloud_ &&
        (!have_planning_cloud_ || !receiptFresh(last_cloud_receipt_ns_, planning_cloud_timeout_sec_))) return false;
    return !have_planning_ready_ || (planning_ready_ &&
      receiptFresh(last_planning_ready_receipt_ns_, planning_ready_timeout_sec_));
  }

  void stopControl(const char * reason)
  {
    if (state_ == State::STOPPED || state_ == State::LANDING_MONITOR) return;
    publishEgoEnable(false);
    changeState(State::STOPPED, reason);
    RCLCPP_WARN(get_logger(), "Offboard output stopped; PX4/pilot owns the vehicle. %s", reason);
  }

  void holdWaitingPosition()
  {
    holdStoppedPosition(waiting_hold_initialized_, waiting_hold_n_, waiting_hold_e_, waiting_hold_d_,
      waiting_braking_, waiting_stopped_since_ns_);
  }

  void holdAfterTrajectoryEnd()
  {
    // There is no checked path beyond the exhausted spline. Brake through PX4's
    // velocity controller, then hold the actual stopping point. Latching position
    // while still moving would pull the vehicle back after its braking distance.
    holdStoppedPosition(completed_hold_initialized_, completed_hold_n_, completed_hold_e_, completed_hold_d_,
      completed_braking_, completed_stopped_since_ns_);
  }

  void holdStoppedPosition(bool & initialized, float & hn, float & he, float & hd,
    bool & braking, int64_t & stopped_since)
  {
    const double speed = std::sqrt(vn_ * vn_ + ve_ * ve_ + vd_ * vd_);
    if (!initialized && speed > 0.2) {
      braking = true; stopped_since = -1;
      publishModeVelocity();
      velocitySetpoint(0.0f, 0.0f, 0.0f);
      return;
    }
    if (!initialized && braking) {
      if (stopped_since < 0) stopped_since = receiptNow();
      if (receiptNow() - stopped_since < 250000000LL) {
        publishModeVelocity(); velocitySetpoint(0.0f, 0.0f, 0.0f); return;
      }
    }
    if (!initialized) {
      hn = n_; he = e_; hd = d_; initialized = true; braking = false; stopped_since = -1;
    }
    positionHold(hn, he, hd);
  }

  void requestMeasuredReplan(uint32_t id)
  {
    if (requested_replan_id_ == id && receiptFresh(last_replan_request_ns_, 0.5)) return;
    std_msgs::msg::UInt32 request; request.data = id; replan_pub_->publish(request);
    requested_replan_id_ = id; last_replan_request_ns_ = receiptNow();
  }

  bool retiredTrajectory(uint32_t id) const
  {
    return std::find(retired_trajectories_.begin(), retired_trajectories_.end(), id) != retired_trajectories_.end();
  }

  bool admitProgress(const quadrotor_msgs::msg::PositionCommand & c)
  {
    if (retiredTrajectory(c.trajectory_id)) { requestMeasuredReplan(c.trajectory_id); return false; }
    const bool new_id = published_trajectory_ && c.trajectory_id != published_trajectory_id_;
    bool terminal = false, expired = false;
    for (auto it = trajectory_times_.rbegin(); it != trajectory_times_.rend(); ++it) {
      if (it->id != c.trajectory_id) continue;
      const double left = static_cast<double>(it->end_ns - now().nanoseconds()) * 1e-9;
      terminal = left <= 0.5; expired = left <= 0.0; break;
    }
    const double speed = std::sqrt(vn_ * vn_ + ve_ * ve_ + vd_ * vd_);
    const double behind = have_progress_direction_ ?
      (n_ - c.position.y) * progress_direction_[0] + (e_ - c.position.x) * progress_direction_[1] +
      (d_ + c.position.z) * progress_direction_[2] : 0.0;
    const double along_velocity = c.velocity.y * progress_direction_[0] +
      c.velocity.x * progress_direction_[1] - c.velocity.z * progress_direction_[2];
    // A new sequence number does not prove spatial freshness. A late segment
    // can still begin behind the aircraft. Genuine reversals that start at the
    // measured position remain valid, as do curved segments away from their tail.
    const bool stale_start = new_id && behind > std::max(0.5, speed * 0.05);
    const bool passed_tail = terminal && behind > std::max(0.35, speed * 0.05) && along_velocity >= -0.1;
    if (!expired && !stale_start && !passed_tail) return true;
    retired_trajectories_.push_back(c.trajectory_id);
    if (retired_trajectories_.size() > 32) retired_trajectories_.pop_front();
    if (!progress_wait_) {
      completed_hold_initialized_ = false; completed_braking_ = speed > 0.2; completed_stopped_since_ns_ = -1;
    }
    progress_wait_ = true;
    requestMeasuredReplan(c.trajectory_id);
    RCLCPP_WARN(get_logger(), "Reject trajectory %u: %s behind=%.2fm speed=%.2fm/s; request measured-state replan",
      c.trajectory_id, expired ? "EXPIRED" : stale_start ? "STALE_HANDOVER" : "PASSED_TAIL", behind, speed);
    return false;
  }

  void blockOldTrajectory()
  {
    // traj_server keeps publishing its last spline even if the planner dies.
    // A returned cloud alone must not authorize resuming that old spline.
    if (!need_new_trajectory_) {
      blocked_trajectory_id_ = ego_cmd_.trajectory_id;
      need_new_trajectory_ = have_ego_cmd_;
    }
  }

  void sendVehicleCommand(uint16_t command, float p1 = 0.0f, float p2 = 0.0f)
  {
    px4_msgs::msg::VehicleCommand c{};
    c.timestamp = stampUs();
    c.param1 = p1; c.param2 = p2;
    c.command = command;
    c.target_system = system_id_;
    c.target_component = component_id_;
    c.source_system = 1;
    c.source_component = 1;
    c.from_external = true;
    cmd_pub_->publish(c);
    last_command_time_ = now();
  }

  bool commandRetryReady() const
  {
    if (last_command_time_.nanoseconds() == 0) return true;
    return (now() - last_command_time_).seconds() >= command_retry_sec_;
  }

  void requestOffboard()
  {
    // VEHICLE_CMD_DO_SET_MODE: param1=1 custom, param2=6 PX4 custom main mode OFFBOARD
    sendVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
  }

  void requestArm()
  {
    sendVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f, 0.0f);
  }

  void requestLand()
  {
    sendVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND, 0.0f, 0.0f);
  }

  void loop()
  {
    // Session stops are latched: a delayed mission callback must never reacquire
    // a vehicle that was handed to PX4 or a pilot.
    if (state_ == State::LANDING_MONITOR || state_ == State::STOPPED) {
      return;
    }
    if(require_scene_ready_)for(const auto &topic:px4_source_topics_) {
      if(get_publishers_info_by_topic(topic).size()>1) {
        publishEgoEnable(false);
        RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),5000,
          "PX4_SOURCE_CONFLICT on %s: multiple PX4 publishers; no new Offboard/arm requests. Isolate ROS domain and namespace.",topic.c_str());
        if(offboard_acquired_)stopControl("Ambiguous PX4 telemetry source");
        else {state_=State::PREPARE;state_enter_time_=now();}
        return;
      }
    }

    // Use monotonic receipt ages: paused/reset simulation time must not make a
    // dead PX4 stream look fresh. PX4's own Offboard-loss action handles a stop.
    if (!statusFresh() || !positionFresh()) {
      if (offboard_acquired_) {
        stopControl("PX4 telemetry stale or position/velocity invalid");
      } else {
        state_ = State::PREPARE;
        state_enter_time_ = now();
        publishEgoEnable(false);
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "Waiting for fresh valid PX4 position/velocity and vehicle status...");
      }
      return;
    }

    const bool offboard = nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    const bool armed = arming_state_ == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    if (state_ == State::LANDING_REQUEST &&
        nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND) {
      publishEgoEnable(false);
      changeState(State::LANDING_MONITOR, "PX4 AUTO_LAND accepted");
      return;
    }
    if (failsafe_ || (offboard_acquired_ && (!offboard || (flight_started_ && !armed))) ||
        (!offboard_acquired_ && (nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL ||
        nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND))) {
      stopControl("PX4 mode changed, failsafe active, or vehicle disarmed");
      return;
    }

    if (landing_requested_ && state_ != State::LANDING_REQUEST) {
      changeState(State::LANDING_REQUEST, "landing latch");
      publishEgoEnable(false);
    }

    if (state_ == State::LANDING_REQUEST) {
      publishModeVelocity();
      velocitySetpoint(0.0f, 0.0f, 0.0f);
      if (commandRetryReady()) requestLand();
      return;
    }

    if(require_scene_ready_&&(!scene_ready_||!receiptFresh(last_scene_receipt_ns_,1.0)||
        !have_active_target_||last_active_target_ns_<scene_open_ns_||!receiptFresh(last_active_target_ns_,1.0))) {
      publishEgoEnable(false);
      if(offboard_acquired_) {
        {std::lock_guard<std::mutex> lock(ego_mutex_);blockOldTrajectory();}
        if(state_==State::MISSION)changeState(State::WAIT_EGO,"scene localization/mission gate closed");
        holdWaitingPosition();
      } else {state_=State::PREPARE;state_enter_time_=now();}
      return;
    }

    if (!offboard_acquired_ && !planningFresh()) {
      state_ = State::PREPARE;
      state_enter_time_ = now();
      publishEgoEnable(false);
      return;
    }

    switch (state_) {
      case State::PREPARE:
        publishModeVelocity();
        velocitySetpoint(0.0f, 0.0f, 0.0f);
        if ((now() - state_enter_time_).seconds() >= prepare_sec_) {
          changeState(State::WAIT_OFFBOARD, "Offboard heartbeat warmed up");
        }
        break;

      case State::WAIT_OFFBOARD:
        publishModeVelocity();
        velocitySetpoint(0.0f, 0.0f, 0.0f);
        if (nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
          offboard_acquired_ = true;
          changeState(State::WAIT_ARM, "OFFBOARD active");
        } else if (commandRetryReady()) {
          RCLCPP_WARN(get_logger(), "Requesting OFFBOARD...");
          requestOffboard();
        }
        break;

      case State::WAIT_ARM:
        publishModeVelocity();
        velocitySetpoint(0.0f, 0.0f, 0.0f);
        if (!planningFresh()) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "Waiting for fresh planning inputs before arming...");
          break;
        }
        if (arming_state_ == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) {
          flight_started_ = true;
          // This is an initial takeoff target, not a relative climb to reapply
          // after any temporary interruption.
          if (!takeoff_target_initialized_) {
            takeoff_target_d_ = d_ - static_cast<float>(takeoff_height_);
            takeoff_n_ = n_; takeoff_e_ = e_;
            takeoff_target_initialized_ = true;
          }
          takeoff_stable_count_ = 0;
          changeState(State::TAKEOFF, "ARMED");
        } else if (!preflight_ok_) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
            "PX4 pre_flight_checks_pass=false; ARM blocked by flight controller");
        } else if (commandRetryReady()) {
          RCLCPP_WARN(get_logger(), "Requesting ARM...");
          requestArm();
        }
        break;

      case State::TAKEOFF:
      {
        if (!planningFresh()) {
          takeoff_stable_count_ = 0;
          holdWaitingPosition();
          break;
        }
        waiting_hold_initialized_ = false;
        publishModeVelocity();
        const float err = takeoff_target_d_ - d_;
        const float vd_cmd = clampf(static_cast<float>(takeoff_kp_) * err,
          -static_cast<float>(takeoff_vmax_), static_cast<float>(takeoff_vmax_));
        const float vn_cmd = clampf((takeoff_n_ - n_) * 0.8f, -0.5f, 0.5f);
        const float ve_cmd = clampf((takeoff_e_ - e_) * 0.8f, -0.5f, 0.5f);
        velocitySetpoint(vn_cmd, ve_cmd, vd_cmd);
        if (std::fabs(err) < 0.20f && std::fabs(vd_) < 0.30f) {
          ++takeoff_stable_count_;
        } else {
          takeoff_stable_count_ = 0;
        }
        if (takeoff_stable_count_ >= 50) {
          hold_n_ = n_; hold_e_ = e_; hold_d_ = d_; hold_initialized_ = true;
          waiting_hold_initialized_ = false;
          changeState(State::WAIT_EGO, "takeoff complete, enable EGO goal");
        }
        break;
      }

      case State::WAIT_EGO:
        holdWaitingPosition();
        if (!planningFresh()) blockOldTrajectory();
        if (planningFresh() && need_new_trajectory_ && ego_enabled_published_ &&
            !receiptFresh(last_goal_retry_ns_, 5.0)) {
          // A false/true execution gate transition erases the planner goal
          // and restarts its detour search. Keep the gate stable instead.
          requestMeasuredReplan(blocked_trajectory_id_);
          goal_retry_pub_->publish(std_msgs::msg::Empty{});
          last_goal_retry_ns_ = receiptNow();
          RCLCPP_WARN(get_logger(),
            "WAIT_EGO recovery request: blocked trajectory=%u; require a new checked trajectory ID",
            blocked_trajectory_id_);
        }
        publishEgoEnable(planningFresh());
        if (planningFresh() && egoFresh() &&
            !ego_trajectory_completed_ &&
            (!need_new_trajectory_ || ego_cmd_.trajectory_id != blocked_trajectory_id_) && admitProgress(ego_cmd_)) {
          need_new_trajectory_ = false;
          waiting_hold_initialized_ = false;
          changeState(State::MISSION, "fresh EGO PositionCommand received");
        } else {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "WAIT_EGO: waiting %s", pos_cmd_topic_.c_str());
        }
        break;

      case State::MISSION:
      {
        if (!planningFresh()) {
          const auto receipt=receiptNow();
          RCLCPP_WARN(get_logger(),
            "Planning input gate closed: cloud_seen=%d cloud_age=%.3fs (max %.3f) ready_seen=%d ready=%d ready_age=%.3fs (max %.3f)",
            int(have_planning_cloud_),last_cloud_receipt_ns_?(receipt-last_cloud_receipt_ns_)*1e-9:-1.,planning_cloud_timeout_sec_,
            int(have_planning_ready_),int(planning_ready_),last_planning_ready_receipt_ns_?(receipt-last_planning_ready_receipt_ns_)*1e-9:-1.,planning_ready_timeout_sec_);
          blockOldTrajectory();
          publishEgoEnable(false);
          waiting_hold_initialized_ = false;
          holdWaitingPosition();
          changeState(State::WAIT_EGO, "planning input timeout; wait for fresh replan");
          break;
        }
        publishEgoEnable(true);
        if (inspection_hold_) {
          if (!hold_initialized_) { hold_n_ = n_; hold_e_ = e_; hold_d_ = d_; hold_initialized_ = true; }
          positionHold(hold_n_, hold_e_, hold_d_);
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "Inspection HOLD active");
          break;
        }
        hold_initialized_ = false;
        quadrotor_msgs::msg::PositionCommand cmd;
        {
          std::lock_guard<std::mutex> lock(ego_mutex_);
          if (!egoFresh()) {
            blockOldTrajectory();
            waiting_hold_initialized_ = false;
            holdWaitingPosition();
            publishEgoEnable(false);
            changeState(State::WAIT_EGO, "EGO command timeout");
            break;
          }
          cmd = ego_cmd_;
        }
        if (cmd.trajectory_flag == quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_COMPLETED) {
          holdAfterTrajectoryEnd();
          requestMeasuredReplan(cmd.trajectory_id);
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "EGO trajectory %u exhausted; brake and wait for a new checked trajectory", cmd.trajectory_id);
          break;
        }
        if (!admitProgress(cmd)) {
          holdAfterTrajectoryEnd(); requestMeasuredReplan(cmd.trajectory_id); break;
        }
        progress_wait_ = false;
        completed_hold_initialized_ = false; completed_braking_ = false; completed_stopped_since_ns_ = -1;
        published_trajectory_ = true; published_trajectory_id_ = cmd.trajectory_id;
        publishEgoSetpoint(cmd);
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "EGO TRACK | ENU p=(%.2f %.2f %.2f) v=(%.2f %.2f %.2f) yaw=%.1fdeg",
          cmd.position.x, cmd.position.y, cmd.position.z,
          cmd.velocity.x, cmd.velocity.y, cmd.velocity.z,
          cmd.yaw * 57.29577951308232);
        break;
      }

      case State::LANDING_REQUEST:
      case State::LANDING_MONITOR:
      case State::STOPPED:
        break;
    }
  }

  std::string px4_namespace_;
  std::string pos_cmd_topic_;
  std::string active_waypoint_topic_;
  std::vector<std::string> px4_source_topics_;
  double takeoff_height_{2.5};
  double takeoff_vmax_{1.0};
  double takeoff_kp_{1.0};
  double ego_timeout_sec_{0.5};
  double prepare_sec_{2.0};
  double command_retry_sec_{1.0};
  double position_timeout_sec_{1.0}, status_timeout_sec_{3.0};
  double planning_cloud_timeout_sec_{1.0}, planning_ready_timeout_sec_{1.0};
  bool require_planning_cloud_{false};
  bool require_scene_ready_{false},scene_ready_{false};
  bool scene_reset_pending_{false},scene_reset_closed_{false},have_local_reference_{false};
  uint8_t local_xy_reset_{0},local_z_reset_{0},local_heading_reset_{0};
  int64_t last_scene_receipt_ns_{-1},scene_open_ns_{-1},last_active_target_ns_{-1};
  mutable rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  int64_t last_position_receipt_ns_{-1}, last_status_receipt_ns_{-1}, last_ego_receipt_ns_{-1};
  int64_t last_cloud_receipt_ns_{-1}, last_planning_ready_receipt_ns_{-1};
  int64_t last_goal_enable_receipt_ns_{-1}, last_goal_retry_ns_{-1};
  bool have_status_{false}, position_valid_{false}, failsafe_{false};
  bool have_planning_cloud_{false}, have_planning_ready_{false}, planning_ready_{false};
  bool offboard_acquired_{false}, flight_started_{false}, takeoff_target_initialized_{false};
  bool waiting_hold_initialized_{false}, need_new_trajectory_{false};
  bool waiting_braking_{false}, completed_braking_{false}, progress_wait_{false};
  int64_t waiting_stopped_since_ns_{-1}, completed_stopped_since_ns_{-1}, last_replan_request_ns_{-1};
  std::array<double, 3> progress_direction_{0, 0, 0};
  bool have_progress_direction_{false}, published_trajectory_{false};
  uint32_t published_trajectory_id_{0}, requested_replan_id_{0};
  struct TrajectoryTime { uint32_t id; int64_t end_ns; };
  std::deque<TrajectoryTime> trajectory_times_;
  std::deque<uint32_t> retired_trajectories_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr replan_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr goal_retry_pub_;
  rclcpp::Subscription<traj_utils::msg::Bspline>::SharedPtr trajectory_sub_;
  bool ego_trajectory_completed_{false}, completed_hold_initialized_{false};
  uint32_t completed_trajectory_id_{0};
  float completed_hold_n_{0}, completed_hold_e_{0}, completed_hold_d_{0};
  uint32_t blocked_trajectory_id_{0};
  float waiting_hold_n_{0}, waiting_hold_e_{0}, waiting_hold_d_{0};

  State state_{State::PREPARE};
  rclcpp::Time state_enter_time_;
  rclcpp::Time last_command_time_;
  uint8_t nav_state_{0};
  uint8_t arming_state_{0};
  bool preflight_ok_{false};
  uint8_t system_id_{1};
  uint8_t component_id_{1};

  bool pos_ready_{false};
  float n_{0}, e_{0}, d_{0}, vn_{0}, ve_{0}, vd_{0};
  float takeoff_target_d_{0}, takeoff_n_{0}, takeoff_e_{0};
  int takeoff_stable_count_{0};

  bool landing_requested_{false};
  bool inspection_hold_{false};
  bool hold_initialized_{false};
  bool hold_at_mission_target_{true};
  bool have_active_target_{false};
  float active_target_n_{0}, active_target_e_{0}, active_target_d_{0};
  float hold_n_{0}, hold_e_{0}, hold_d_{0};
  bool ego_enabled_published_{false};
  bool ego_enable_initialized_{false};

  mutable std::mutex ego_mutex_;
  quadrotor_msgs::msg::PositionCommand ego_cmd_;
  bool have_ego_cmd_{false};

  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr traj_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ego_enable_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr ack_sub_;
  rclcpp::Subscription<quadrotor_msgs::msg::PositionCommand>::SharedPtr ego_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr landing_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr planning_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr scene_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hold_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr active_waypoint_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#ifndef INSPECTION_SCENE_REGRESSION
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EgoOffboardTracker>());
  rclcpp::shutdown();
  return 0;
}
#endif
