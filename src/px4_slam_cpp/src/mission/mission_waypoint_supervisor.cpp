#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/vehicle_local_position.hpp>

#include "px4_slam_cpp/px4_v117_topics.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>

#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

using json = nlohmann::json;


struct MissionWaypointNED
{
  float n{0.0f};
  float e{0.0f};
  float d{0.0f};
};


static float distance3D(
  const MissionWaypointNED & a,
  const MissionWaypointNED & b)
{
  const float dn = b.n - a.n;
  const float de = b.e - a.e;
  const float dd = b.d - a.d;

  return std::sqrt(
    dn * dn +
    de * de +
    dd * dd);
}


class MissionWaypointSupervisor : public rclcpp::Node
{
#ifdef INSPECTION_SCENE_REGRESSION
  friend class SceneGateRegression;
#endif
public:
  explicit MissionWaypointSupervisor(const rclcpp::NodeOptions &options=rclcpp::NodeOptions())
  : Node("mission_waypoint_supervisor",options)
  {
    order_topic_ = declare_parameter<std::string>(
      "order_topic",
      "/mission/waypoints_order");

    const std::string px4_namespace =
      declare_parameter<std::string>("px4_namespace", "");
    const std::string default_position_topic =
      px4_slam_cpp::versioned_px4_topic<px4_msgs::msg::VehicleLocalPosition>(
        px4_namespace, "/fmu/out/vehicle_local_position");

    position_topic_ = declare_parameter<std::string>(
      "position_topic",
      default_position_topic);

    active_waypoint_topic_ = declare_parameter<std::string>(
      "active_waypoint_topic",
      "/mission/active_waypoint");

    hold_topic_ = declare_parameter<std::string>(
      "hold_topic",
      "/mission/inspection_hold");

    state_topic_ = declare_parameter<std::string>(
      "state_topic",
      "/mission/inspection_state");

    landing_topic_ = declare_parameter<std::string>(
      "landing_topic",
      "/mission/landing_active");

    completed_index_topic_ = declare_parameter<std::string>(
      "completed_index_topic",
      "/mission/completed_waypoint_index");

    update_rate_hz_ = std::max(
      1.0,
      declare_parameter<double>(
        "update_rate_hz",
        20.0));

    arrival_radius_xy_ = static_cast<float>(
      declare_parameter<double>(
        "arrival_radius_xy",
        0.80));

    arrival_radius_z_ = static_cast<float>(
      declare_parameter<double>(
        "arrival_radius_z",
        0.50));

    drift_radius_xy_ = static_cast<float>(
      declare_parameter<double>(
        "drift_radius_xy",
        1.20));

    drift_radius_z_ = static_cast<float>(
      declare_parameter<double>(
        "drift_radius_z",
        0.80));

    arrival_speed_max_ = static_cast<float>(
      declare_parameter<double>(
        "arrival_speed_max",
        0.60));

    arrival_relaxed_speed_max_ = static_cast<float>(
      declare_parameter<double>(
        "arrival_relaxed_speed_max",
        0.90));

    arrival_confirm_sec_ = std::max(
      0.1,
      declare_parameter<double>(
        "arrival_confirm_sec",
        0.6));

    arrival_settle_timeout_sec_ = std::max(
      arrival_confirm_sec_,
      declare_parameter<double>(
        "arrival_settle_timeout_sec",
        6.0));

    position_timeout_sec_ = std::max(
      0.1,
      declare_parameter<double>(
        "position_timeout_sec",
        0.5));

    hover_duration_sec_ = std::max(
      0.1,
      declare_parameter<double>(
        "hover_duration_sec",
        3.0));

    /*
     * 最后一个巡检点完成后，不直接飞向地面(0,0,0)，
     * 而是先返回起飞点上方的安全悬停高度。
     * NED中向上为d减小。
     */
    return_home_height_m_ = std::max(
      0.5,
      declare_parameter<double>(
        "return_home_height_m",
        2.5));

    return_arrival_radius_xy_ = static_cast<float>(
      declare_parameter<double>(
        "return_arrival_radius_xy",
        0.60));

    return_arrival_radius_z_ = static_cast<float>(
      declare_parameter<double>(
        "return_arrival_radius_z",
        0.45));

    return_confirm_sec_ = std::max(
      0.1,
      declare_parameter<double>(
        "return_confirm_sec",
        1.0));

    assume_home_at_origin_ = declare_parameter<bool>(
      "assume_home_at_origin",
      true);

    drift_radius_xy_ = std::max(
      drift_radius_xy_,
      arrival_radius_xy_);

    drift_radius_z_ = std::max(
      drift_radius_z_,
      arrival_radius_z_);

    auto latched_qos = rclcpp::QoS(10)
      .reliable()
      .transient_local()
      .keep_last(10);

    auto px4_qos = rclcpp::QoS(10)
      .best_effort()
      .keep_last(10);

    require_scene_ready_=declare_parameter<bool>("require_scene_ready",false);
    scene_sub_=create_subscription<std_msgs::msg::Bool>("/inspection_scene/ready",rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg){scene_ready_=msg->data;scene_receipt_=std::chrono::steady_clock::now();});

    order_sub_ = create_subscription<std_msgs::msg::String>(
      order_topic_,
      latched_qos,
      std::bind(
        &MissionWaypointSupervisor::orderCallback,
        this,
        std::placeholders::_1));

    position_sub_ =
      create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        position_topic_,
        px4_qos,
        std::bind(
          &MissionWaypointSupervisor::positionCallback,
          this,
          std::placeholders::_1));

    active_waypoint_pub_ =
      create_publisher<geometry_msgs::msg::PoseStamped>(
        active_waypoint_topic_,
        latched_qos);

    hold_pub_ = create_publisher<std_msgs::msg::Bool>(
      hold_topic_,
      latched_qos);

    state_pub_ = create_publisher<std_msgs::msg::String>(
      state_topic_,
      latched_qos);

    landing_pub_ = create_publisher<std_msgs::msg::Bool>(
      landing_topic_,
      latched_qos);

    completed_index_pub_ = create_publisher<std_msgs::msg::Int32>(
      completed_index_topic_,
      latched_qos);

    const auto period = std::chrono::duration_cast<
      std::chrono::milliseconds>(
        std::chrono::duration<double>(
          1.0 / update_rate_hz_));

    timer_ = create_wall_timer(
      period,
      std::bind(
        &MissionWaypointSupervisor::loop,
        this));

    RCLCPP_WARN(
      get_logger(),
      "Mission Waypoint Supervisor + Return Home Started");

    RCLCPP_INFO(
      get_logger(),
      "Arrival strict XY/Z=%.2f/%.2f m speed<=%.2f m/s | drift XY/Z=%.2f/%.2f m | confirm=%.2f s | settle timeout=%.2f s",
      arrival_radius_xy_,
      arrival_radius_z_,
      arrival_speed_max_,
      drift_radius_xy_,
      drift_radius_z_,
      arrival_confirm_sec_,
      arrival_settle_timeout_sec_);

    RCLCPP_INFO(
      get_logger(),
      "Return home height=%.2f m | arrival XY/Z=%.2f/%.2f m",
      return_home_height_m_,
      return_arrival_radius_xy_,
      return_arrival_radius_z_);
  }

private:
  enum class State
  {
    WAIT_MISSION,
    TRANSIT,
    ARRIVAL_CONFIRM,
    INSPECTION_HOVER,
    RETURN_HOME,
    RETURN_HOME_CONFIRM,
    HOME_HOLD,
    LANDING
  };


  static const char * stateName(State state)
  {
    switch (state)
    {
      case State::WAIT_MISSION:
        return "WAIT_MISSION";
      case State::TRANSIT:
        return "TRANSIT";
      case State::ARRIVAL_CONFIRM:
        return "ARRIVAL_CONFIRM";
      case State::INSPECTION_HOVER:
        return "INSPECTION_HOVER";
      case State::RETURN_HOME:
        return "RETURN_HOME";
      case State::RETURN_HOME_CONFIRM:
        return "RETURN_HOME_CONFIRM";
      case State::HOME_HOLD:
        return "HOME_HOLD";
      case State::LANDING:
        return "LANDING";
    }

    return "UNKNOWN";
  }


  bool sameMission(
    const std::vector<MissionWaypointNED> & a,
    const std::vector<MissionWaypointNED> & b,
    const MissionWaypointNED & return_target) const
  {
    if (a.size() != b.size()) {
      return false;
    }

    for (std::size_t i = 0; i < a.size(); ++i)
    {
      if (distance3D(a[i], b[i]) > 0.01f) {
        return false;
      }
    }

    return
      have_home_waypoint_ &&
      distance3D(return_home_target_, return_target) <= 0.01f;
  }


  void resetTimersLocked()
  {
    confirm_start_time_ = rclcpp::Time(
      0,
      0,
      RCL_ROS_TIME);

    hover_start_time_ = rclcpp::Time(
      0,
      0,
      RCL_ROS_TIME);

    settle_enter_time_ = rclcpp::Time(
      0,
      0,
      RCL_ROS_TIME);
  }


  void orderCallback(
    const std_msgs::msg::String::SharedPtr msg)
  {
    if (!msg) {
      return;
    }

    try
    {
      const json root = json::parse(msg->data);

      if (!root.is_array() || root.empty())
      {
        RCLCPP_ERROR(
          get_logger(),
          "Mission waypoint order is empty.");
        return;
      }

      std::vector<MissionWaypointNED> parsed;
      parsed.reserve(root.size());

      for (const auto & item : root)
      {
        MissionWaypointNED waypoint;

        waypoint.n = static_cast<float>(
          item.at("ned_n").get<double>());
        waypoint.e = static_cast<float>(
          item.at("ned_e").get<double>());
        waypoint.d = static_cast<float>(
          item.at("ned_d").get<double>());

        if (!std::isfinite(waypoint.n) ||
            !std::isfinite(waypoint.e) ||
            !std::isfinite(waypoint.d))
        {
          continue;
        }

        parsed.push_back(waypoint);
      }

      if (parsed.empty())
      {
        RCLCPP_ERROR(
          get_logger(),
          "No valid waypoint in mission order.");
        return;
      }

      MissionWaypointNED home_ground;
      bool home_detected = false;

      if (parsed.size() >= 2)
      {
        const auto & last = parsed.back();
        const float origin_distance = std::sqrt(
          last.n * last.n +
          last.e * last.e +
          last.d * last.d);

        if (root.back().value("home",false) || origin_distance < 0.80f)
        {
          home_ground = last;
          parsed.pop_back();
          home_detected = true;
        }
      }

      if (!home_detected && assume_home_at_origin_)
      {
        home_ground = MissionWaypointNED{};
        home_detected = true;
      }

      if (parsed.empty())
      {
        RCLCPP_ERROR(
          get_logger(),
          "No inspection waypoint remains after separating home point.");
        return;
      }

      MissionWaypointNED return_target = home_ground;
      return_target.d =
        home_ground.d -
        static_cast<float>(return_home_height_m_);

      std::lock_guard<std::mutex> lock(mutex_);

      const auto scene_id=root.back().value("scene_mission_id",std::string());
      const auto revision=root.back().value("reference_revision",uint64_t(0));
      if(!scene_id.empty()&&scene_id==scene_mission_id_) {
        if(revision<scene_reference_revision_)return;
        if(revision>scene_reference_revision_) {
          // A stopped relocalization changes coordinates, not task identity.
          // Verify a rigid re-expression before retaining completed waypoints.
          bool rigid=home_detected&&have_home_waypoint_&&parsed.size()==inspection_waypoints_.size();
          for(size_t i=0;rigid&&i<parsed.size();++i) {
            rigid=std::abs(distance3D(parsed[i],home_ground)-distance3D(inspection_waypoints_[i],home_ground_waypoint_))<.05;
            if(i)rigid=rigid&&std::abs(distance3D(parsed[i],parsed[i-1])-distance3D(inspection_waypoints_[i],inspection_waypoints_[i-1]))<.05;
          }
          if(!rigid){RCLCPP_ERROR(get_logger(),"Reject scene revision: task geometry changed");return;}
          inspection_waypoints_=std::move(parsed);home_ground_waypoint_=home_ground;return_home_target_=return_target;
          scene_reference_revision_=revision;
          if(state_==State::ARRIVAL_CONFIRM||state_==State::INSPECTION_HOVER)state_=State::TRANSIT;
          if(state_==State::RETURN_HOME_CONFIRM||state_==State::HOME_HOLD)state_=State::RETURN_HOME;
          resetTimersLocked();
          RCLCPP_INFO(get_logger(),"Scene reference revision %lu applied; continue waypoint %zu/%zu",revision,current_waypoint_index_+1,inspection_waypoints_.size());
          return;
        }
      }

      if (sameMission(
          inspection_waypoints_,
          parsed,
          return_target))
      {
        return;
      }

      inspection_waypoints_ = std::move(parsed);
      scene_mission_id_=scene_id;scene_reference_revision_=revision;
      home_ground_waypoint_ = home_ground;
      return_home_target_ = return_target;
      have_home_waypoint_ = home_detected;

      current_waypoint_index_ = 0;
      state_ = State::TRANSIT;
      hold_requested_ = false;
      resetTimersLocked();

      RCLCPP_WARN(
        get_logger(),
        "New inspection mission: %zu mandatory points",
        inspection_waypoints_.size());

      if (home_detected)
      {
        RCLCPP_INFO(
          get_logger(),
          "Final home point separated once: ground NED(%.2f, %.2f, %.2f), return target NED(%.2f, %.2f, %.2f)",
          home_ground_waypoint_.n,
          home_ground_waypoint_.e,
          home_ground_waypoint_.d,
          return_home_target_.n,
          return_home_target_.e,
          return_home_target_.d);
      }
    }
    catch (const std::exception & ex)
    {
      RCLCPP_ERROR(
        get_logger(),
        "Failed to parse waypoint order: %s",
        ex.what());
    }
  }


  void positionCallback(
    const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg)
  {
    if (!msg ||
        !std::isfinite(msg->x) ||
        !std::isfinite(msg->y) ||
        !std::isfinite(msg->z))
    {
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    vehicle_position_.n = msg->x;
    vehicle_position_.e = msg->y;
    vehicle_position_.d = msg->z;

    vehicle_velocity_.n =
      std::isfinite(msg->vx) ? msg->vx : 0.0f;
    vehicle_velocity_.e =
      std::isfinite(msg->vy) ? msg->vy : 0.0f;
    vehicle_velocity_.d =
      std::isfinite(msg->vz) ? msg->vz : 0.0f;

    have_position_ = true;
    last_position_time_ = now();
  }


  bool activeWaypointLocked(
    MissionWaypointNED & waypoint) const
  {
    if (state_ == State::RETURN_HOME ||
        state_ == State::RETURN_HOME_CONFIRM ||
        state_ == State::HOME_HOLD ||
        state_ == State::LANDING)
    {
      if (!have_home_waypoint_) {
        return false;
      }

      waypoint = return_home_target_;
      return true;
    }

    if (current_waypoint_index_ >=
        inspection_waypoints_.size())
    {
      return false;
    }

    waypoint = inspection_waypoints_[current_waypoint_index_];
    return true;
  }


  void publishActiveWaypoint(
    const MissionWaypointNED & waypoint)
  {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "ego_map";

    msg.pose.position.x = waypoint.e;
    msg.pose.position.y = waypoint.n;
    msg.pose.position.z = -waypoint.d;
    msg.pose.orientation.w = 1.0;

    active_waypoint_pub_->publish(msg);
  }


  void publishHold(bool hold)
  {
    std_msgs::msg::Bool msg;
    msg.data = hold;
    hold_pub_->publish(msg);
  }


  void publishLandingActive(bool active)
  {
    std_msgs::msg::Bool msg;
    msg.data = active;
    landing_pub_->publish(msg);
  }


  void publishCompletedIndex(std::size_t index)
  {
    std_msgs::msg::Int32 msg;
    msg.data = static_cast<int32_t>(index);
    completed_index_pub_->publish(msg);
  }


  void publishState(
    State state,
    std::size_t current_index,
    std::size_t total_count,
    float distance_xy,
    float distance_z,
    float speed,
    bool hold)
  {
    std_msgs::msg::String msg;
    std::ostringstream stream;

    stream
      << "{"
      << "\"state\":\"" << stateName(state) << "\","
      << "\"current_index\":" << current_index << ","
      << "\"total\":" << total_count << ","
      << "\"distance_xy\":" << distance_xy << ","
      << "\"distance_z\":" << distance_z << ","
      << "\"speed\":" << speed << ","
      << "\"hold\":" << (hold ? "true" : "false")
      << "}";

    msg.data = stream.str();
    state_pub_->publish(msg);
  }


  void loop()
  {
    if(require_scene_ready_&&(!scene_ready_||
        std::chrono::duration<double>(std::chrono::steady_clock::now()-scene_receipt_).count()>1.0)) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if(state_==State::INSPECTION_HOVER||state_==State::ARRIVAL_CONFIRM)state_=State::TRANSIT;
        if(state_==State::RETURN_HOME_CONFIRM||state_==State::HOME_HOLD)state_=State::RETURN_HOME;
        resetTimersLocked();
      }
      publishHold(true);
      return;
    }
    MissionWaypointNED active_waypoint;
    MissionWaypointNED vehicle_position;
    MissionWaypointNED vehicle_velocity;

    State state_snapshot;
    std::size_t index_snapshot = 0;
    std::size_t total_snapshot = 0;
    bool have_position = false;
    bool have_active = false;
    rclcpp::Time last_position_time_snapshot(0, 0, RCL_ROS_TIME);

    {
      std::lock_guard<std::mutex> lock(mutex_);

      have_position = have_position_;
      state_snapshot = state_;
      index_snapshot = current_waypoint_index_;
      total_snapshot = inspection_waypoints_.size();
      vehicle_position = vehicle_position_;
      vehicle_velocity = vehicle_velocity_;
      last_position_time_snapshot = last_position_time_;
      have_active = activeWaypointLocked(active_waypoint);
    }

    const rclcpp::Time loop_now = now();
    const bool position_fresh = have_position &&
      last_position_time_snapshot.nanoseconds() != 0 &&
      (loop_now - last_position_time_snapshot).seconds() <= position_timeout_sec_;

    if (!position_fresh || !have_active)
    {
      publishHold(true);
      publishState(
        state_snapshot,
        index_snapshot,
        total_snapshot,
        0.0f,
        0.0f,
        0.0f,
        true);

      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        1000,
        "Supervisor waiting: position=%s active_waypoint=%s inspection_count=%zu",
        position_fresh ? "READY" : "STALE/MISSING",
        have_active ? "READY" : "MISSING",
        total_snapshot);
      return;
    }

    const float error_n = active_waypoint.n - vehicle_position.n;
    const float error_e = active_waypoint.e - vehicle_position.e;
    const float error_d = active_waypoint.d - vehicle_position.d;

    const float distance_xy = std::hypot(error_n, error_e);
    const float distance_z = std::fabs(error_d);

    const float speed = std::sqrt(
      vehicle_velocity.n * vehicle_velocity.n +
      vehicle_velocity.e * vehicle_velocity.e +
      vehicle_velocity.d * vehicle_velocity.d);

    const rclcpp::Time current_time = loop_now;

    bool hold = true;
    State final_state;
    std::size_t final_index = 0;
    MissionWaypointNED final_active;
    bool have_final_active = false;

    {
      std::lock_guard<std::mutex> lock(mutex_);

      const bool inspection_arrival =
        distance_xy <= arrival_radius_xy_ &&
        distance_z <= arrival_radius_z_;

      const bool inspection_drift =
        distance_xy <= drift_radius_xy_ &&
        distance_z <= drift_radius_z_;

      const bool return_arrival =
        distance_xy <= return_arrival_radius_xy_ &&
        distance_z <= return_arrival_radius_z_;

      const bool return_drift =
        distance_xy <=
          std::max(drift_radius_xy_, return_arrival_radius_xy_ + 0.30f) &&
        distance_z <=
          std::max(drift_radius_z_, return_arrival_radius_z_ + 0.20f);

      const bool speed_stable =
        speed <= arrival_speed_max_;

      if (state_ == State::TRANSIT)
      {
        // IMPORTANT: do NOT freeze the aircraft at the first entry into the
        // arrival radius. At high speed this used to capture the current
        // position too early, causing overshoot / reacquire loops and mission
        // deadlock. Keep EGO tracking the actual waypoint until the aircraft
        // is both close and slow for a continuous confirmation window.
        hold_requested_ = false;

        if (inspection_arrival)
        {
          state_ = State::ARRIVAL_CONFIRM;
          hold_requested_ = false;
          settle_enter_time_ = current_time;
          confirm_start_time_ = speed_stable ? current_time : rclcpp::Time(0, 0, RCL_ROS_TIME);

          RCLCPP_WARN(
            get_logger(),
            "WP[%zu] entered arrival zone -> settle/confirm (EGO remains active)",
            current_waypoint_index_);
        }
      }
      else if (state_ == State::ARRIVAL_CONFIRM)
      {
        // Keep following the EGO terminal trajectory during confirmation.
        // HOLD is asserted only after arrival is confirmed.
        hold_requested_ = false;

        if (!inspection_drift)
        {
          state_ = State::TRANSIT;
          hold_requested_ = false;
          resetTimersLocked();

          RCLCPP_WARN(
            get_logger(),
            "WP[%zu] left drift zone during settle -> resume transit",
            current_waypoint_index_);
        }
        else
        {
          const bool strict_stable = inspection_arrival && speed_stable;

          if (strict_stable)
          {
            if (confirm_start_time_.nanoseconds() == 0) {
              confirm_start_time_ = current_time;
            }
          }
          else
          {
            confirm_start_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
          }

          const bool strict_confirmed =
            confirm_start_time_.nanoseconds() != 0 &&
            (current_time - confirm_start_time_).seconds() >= arrival_confirm_sec_;

          // Deadlock guard for small steady-state tracking error: after a
          // bounded settle interval, accept only if the aircraft is still
          // inside the larger drift envelope and has nearly stopped. This
          // never accepts a fast fly-through or an unreachable distant point.
          const bool relaxed_confirmed =
            settle_enter_time_.nanoseconds() != 0 &&
            (current_time - settle_enter_time_).seconds() >= arrival_settle_timeout_sec_ &&
            inspection_drift &&
            speed <= arrival_relaxed_speed_max_;

          if (strict_confirmed || relaxed_confirmed)
          {
            state_ = State::INSPECTION_HOVER;
            hold_requested_ = true;
            hover_start_time_ = current_time;

            if (relaxed_confirmed && !strict_confirmed)
            {
              RCLCPP_WARN(
                get_logger(),
                "WP[%zu] accepted by relaxed settle guard: xy=%.2f z=%.2f speed=%.2f",
                current_waypoint_index_, distance_xy, distance_z, speed);
            }

            RCLCPP_WARN(
              get_logger(),
              "WP[%zu] ARRIVED -> inspection hover %.2f sec",
              current_waypoint_index_,
              hover_duration_sec_);
          }
        }
      }
      else if (state_ == State::INSPECTION_HOVER)
      {
        hold_requested_ = true;

        if (!inspection_drift)
        {
          state_ = State::TRANSIT;
          hold_requested_ = false;
          resetTimersLocked();

          RCLCPP_ERROR(
            get_logger(),
            "WP[%zu] hover drift exceeded -> reacquire",
            current_waypoint_index_);
        }
        else if ((current_time - hover_start_time_).seconds() >=
                 hover_duration_sec_)
        {
          const std::size_t completed_index =
            current_waypoint_index_;

          publishCompletedIndex(completed_index);

          RCLCPP_WARN(
            get_logger(),
            "WP[%zu/%zu] INSPECTION COMPLETE",
            completed_index + 1,
            inspection_waypoints_.size());

          ++current_waypoint_index_;
          resetTimersLocked();

          if (current_waypoint_index_ >=
              inspection_waypoints_.size())
          {
            state_ = State::RETURN_HOME;
            hold_requested_ = false;

            RCLCPP_WARN(
              get_logger(),
              "ALL INSPECTION WAYPOINTS COMPLETE -> RETURN HOME NED(%.2f, %.2f, %.2f)",
              return_home_target_.n,
              return_home_target_.e,
              return_home_target_.d);
          }
          else
          {
            state_ = State::TRANSIT;
            hold_requested_ = false;
          }
        }
      }
      else if (state_ == State::RETURN_HOME)
      {
        hold_requested_ = false;

        if (return_arrival)
        {
          state_ = State::RETURN_HOME_CONFIRM;
          hold_requested_ = false;
          settle_enter_time_ = current_time;
          confirm_start_time_ = speed_stable ? current_time : rclcpp::Time(0, 0, RCL_ROS_TIME);

          RCLCPP_WARN(
            get_logger(),
            "Entered home arrival zone -> settle/confirm (EGO remains active)");
        }
      }
      else if (state_ == State::RETURN_HOME_CONFIRM)
      {
        hold_requested_ = false;

        if (!return_drift)
        {
          state_ = State::RETURN_HOME;
          hold_requested_ = false;
          resetTimersLocked();
        }
        else
        {
          const bool strict_stable = return_arrival && speed_stable;
          if (strict_stable)
          {
            if (confirm_start_time_.nanoseconds() == 0) {
              confirm_start_time_ = current_time;
            }
          }
          else
          {
            confirm_start_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
          }

          const bool strict_confirmed =
            confirm_start_time_.nanoseconds() != 0 &&
            (current_time - confirm_start_time_).seconds() >= return_confirm_sec_;

          const bool relaxed_confirmed =
            settle_enter_time_.nanoseconds() != 0 &&
            (current_time - settle_enter_time_).seconds() >= arrival_settle_timeout_sec_ &&
            return_drift &&
            speed <= arrival_relaxed_speed_max_;

          if (strict_confirmed || relaxed_confirmed)
          {
            state_ = State::LANDING;
            hold_requested_ = true;

            RCLCPP_WARN(
              get_logger(),
              "RETURN HOME COMPLETE -> LANDING requested at %.2f m above takeoff point",
              return_home_height_m_);
          }
        }
      }
      else if (state_ == State::HOME_HOLD)
      {
        hold_requested_ = true;
      }
      else if (state_ == State::LANDING)
      {
        /*
         * 这里只发布明确的降落意图。真正的PX4 NAV_LAND命令由
         * Offboard Tracker发送，随后PX4 AUTO_LAND接管最后下降。
         */
        hold_requested_ = true;
      }

      hold = hold_requested_;
      final_state = state_;
      final_index = current_waypoint_index_;
      have_final_active = activeWaypointLocked(final_active);
    }

    if (have_final_active) {
      publishActiveWaypoint(final_active);
    }

    publishHold(hold);
    publishState(
      final_state,
      final_index,
      total_snapshot,
      distance_xy,
      distance_z,
      speed,
      hold);

    publishLandingActive(final_state == State::LANDING);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      500,
      "[MISSION] state=%s | WP=%zu/%zu | xy=%.2f z=%.2f speed=%.2f | hold=%s",
      stateName(final_state),
      std::min(final_index + 1, total_snapshot),
      total_snapshot,
      distance_xy,
      distance_z,
      speed,
      hold ? "YES" : "NO");
  }


  std::string order_topic_;
  std::string position_topic_;
  std::string active_waypoint_topic_;
  std::string hold_topic_;
  std::string state_topic_;
  std::string landing_topic_;
  std::string completed_index_topic_;

  double update_rate_hz_{20.0};

  float arrival_radius_xy_{0.80f};
  float arrival_radius_z_{0.50f};
  float drift_radius_xy_{1.20f};
  float drift_radius_z_{0.80f};
  float arrival_speed_max_{0.60f};
  float arrival_relaxed_speed_max_{0.90f};

  double arrival_confirm_sec_{0.6};
  double arrival_settle_timeout_sec_{6.0};
  double hover_duration_sec_{3.0};
  double position_timeout_sec_{0.5};

  double return_home_height_m_{2.5};
  float return_arrival_radius_xy_{0.60f};
  float return_arrival_radius_z_{0.45f};
  double return_confirm_sec_{1.0};
  bool assume_home_at_origin_{true};

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
    order_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr
    position_sub_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr
    active_waypoint_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr
    hold_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr
    state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr
    landing_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr
    completed_index_pub_;

  rclcpp::TimerBase::SharedPtr timer_;

  mutable std::mutex mutex_;

  bool require_scene_ready_=false,scene_ready_=false;
  std::chrono::steady_clock::time_point scene_receipt_{};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr scene_sub_;
  std::vector<MissionWaypointNED> inspection_waypoints_;
  std::string scene_mission_id_;
  uint64_t scene_reference_revision_=0;
  MissionWaypointNED home_ground_waypoint_;
  MissionWaypointNED return_home_target_;
  bool have_home_waypoint_{false};

  std::size_t current_waypoint_index_{0};
  State state_{State::WAIT_MISSION};
  bool hold_requested_{true};

  MissionWaypointNED vehicle_position_;
  MissionWaypointNED vehicle_velocity_;
  bool have_position_{false};
  rclcpp::Time last_position_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Time confirm_start_time_{
    0,
    0,
    RCL_ROS_TIME};

  rclcpp::Time hover_start_time_{
    0,
    0,
    RCL_ROS_TIME};

  rclcpp::Time settle_enter_time_{
    0,
    0,
    RCL_ROS_TIME};
};


#ifndef INSPECTION_SCENE_REGRESSION
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(
    std::make_shared<MissionWaypointSupervisor>());
  rclcpp::shutdown();
  return 0;
}
#endif
