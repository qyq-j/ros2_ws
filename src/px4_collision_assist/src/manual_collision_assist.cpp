#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <px4_msgs/msg/obstacle_distance.hpp>
#include <px4_msgs/msg/manual_control_setpoint.hpp>
#include <px4_msgs/msg/collision_constraints.hpp>
#include <px4_collision_assist/manual_obstacle_geometry.hpp>
#include <px4_collision_assist/manual_obstacle_assessment.hpp>
#include <px4_collision_assist/px4_v117_topics.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <nlohmann/json.hpp>
#include <chrono>
#include <cstring>
#include <deque>
#include <optional>

namespace mo = px4_collision_assist::manual_obstacle;
class ManualCollisionAssist : public rclcpp::Node {
  using Steady = std::chrono::steady_clock;
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Odom = nav_msgs::msg::Odometry;
  using Manual = px4_msgs::msg::ManualControlSetpoint;
  using Constraints = px4_msgs::msg::CollisionConstraints;
  struct Pose { int64_t stamp; Eigen::Quaterniond q; Eigen::Vector3d velocity; };
public:
  explicit ManualCollisionAssist(const rclcpp::NodeOptions &options = rclcpp::NodeOptions()) : Node("manual_collision_assist", options) {
    ns_ = px4_collision_assist::normalize_px4_namespace(declare_parameter<std::string>("px4_namespace", "uav_1"));
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/livox/lidar_points");
    odom_topic_ = declare_parameter<std::string>("odometry_topic", "/odom");
    odom_frame_ = declare_parameter<std::string>("odometry_frame", "odom");
    use_ray_evidence_ = declare_parameter<bool>("use_ray_evidence",false);
    use_hit_path_evidence_ = declare_parameter<bool>("use_hit_path_evidence",true);
    // PX4 CP_DIST stays configured at the flight controller. Only fresh
    // POSCTL reports may receive companion obstacle data; OFFBOARD is EGO-owned.
    position_mode_only_ = declare_parameter<bool>("position_mode_only",true);
    frames_ = declare_parameter<std::vector<std::string>>("sensor_frames", {"mid360s", "mid360s::mid360s", "mid360s_lidar", "unitree_lidar", "unitree_lidar::unitree_lidar"});
    const auto mount = declare_parameter<std::vector<double>>("base_to_sensor", {.08, 0., .08, 0., .122173048, 0.});
    if (mount.size() != 6) throw std::invalid_argument("base_to_sensor requires XYZ/RPY");
    std::array<double, 6> values; std::copy(mount.begin(), mount.end(), values.begin());
    body_sensor_ = mo::mounting(values);
    config_.range_min = declare_parameter<double>("range_min_m", .2);
    config_.range_max = declare_parameter<double>("range_max_m", 30.);
    config_.height_above = declare_parameter<double>("height_above_m", .6);
    config_.height_below = declare_parameter<double>("height_below_m", .45);
    config_.inflation_radius = declare_parameter<double>("inflation_radius_m", .40);
    config_.angular_inflation = !declare_parameter<bool>("corridor_mode", false);
    if (!config_.angular_inflation)
      RCLCPP_WARN(get_logger(), "Raw radial bins enabled: PX4 CP_CORRIDOR=1 is required; confirm controller build and parameters while disarmed.");
    const auto self = declare_parameter<std::vector<double>>("self_filter_half_size_m", {.36, .36, .20});
    if (self.size() != 3) throw std::invalid_argument("self_filter_half_size_m requires XYZ");
    config_.self_half_size = Eigen::Vector3d(self[0],self[1],self[2]);
    config_.validate();
    timeout_ = declare_parameter<double>("data_timeout_s", .25);
    attitude_gap_ = declare_parameter<double>("attitude_bracket_max_s", .15);
    deadzone_ = declare_parameter<double>("stick_deadzone", .10);
    diagnostic_.clearance = declare_parameter<double>("diagnostic_clearance_m", .60);
    diagnostic_.delay = declare_parameter<double>("diagnostic_delay_s", .4);
    diagnostic_.deceleration = declare_parameter<double>("diagnostic_deceleration_mps2", 2.);
    diagnostic_.probe_half_angle_deg = declare_parameter<double>("direction_probe_half_angle_deg", 10.);
    diagnostic_.release_hysteresis = declare_parameter<double>("diagnostic_release_hysteresis_m", .02);
    diagnostic_.preview = declare_parameter<double>("diagnostic_preview_s", 0.);
    diagnostic_.warning_horizon = declare_parameter<double>("diagnostic_warning_horizon_s", 1.5);
    diagnostic_.manual_speed = declare_parameter<double>("diagnostic_manual_speed_mps", 1.5);
    visualization_range_ = declare_parameter<double>("visualization_range_m", 8.);
    diagnostic_.validate();
    for (double v : {timeout_, attitude_gap_, deadzone_, visualization_range_})
      if (!std::isfinite(v) || v < 0) throw std::invalid_argument("Invalid assist parameter");
    if (timeout_ <= 0 || timeout_ > .4 || attitude_gap_ <= 0 || deadzone_ >= 1 || visualization_range_ <= 0)
      throw std::invalid_argument("Invalid assist timing or stick envelope");
    warnClearance();
    output_topic_ = px4_collision_assist::unversioned_px4_topic(ns_, "/fmu/in/obstacle_distance");
    pub_ = create_publisher<px4_msgs::msg::ObstacleDistance>(output_topic_, rclcpp::QoS(1).best_effort().durability_volatile());
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", rclcpp::QoS(1).reliable().transient_local());
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/markers", rclcpp::QoS(1).reliable().transient_local());
    auto sensor = rclcpp::SensorDataQoS().keep_last(10);
    odom_sub_ = create_subscription<Odom>(odom_topic_, sensor, [this](Odom::ConstSharedPtr msg){ odometry(*msg); });
    cloud_sub_ = create_subscription<Cloud>(cloud_topic_, rclcpp::SensorDataQoS().keep_last(1),
      [this](Cloud::ConstSharedPtr msg){
        // Keep DDS matched for immediate pilot takeover, but do not decode,
        // cache, project or timestamp scans while the controller is inactive.
        if (position_mode_only_ && !positionModeActive()) {
          ++standby_dropped_scans_;
          return;
        }
        const int64_t stamp = stampNs(msg->header.stamp);
        if (stamp <= 0 || (!frames_.empty() && std::find(frames_.begin(), frames_.end(), msg->header.frame_id) == frames_.end())) {
          pending_.reset(); reason_ = "INVALID_CLOUD_FRAME_OR_STAMP"; return;
        }
        if (stamp <= last_cloud_stamp_) {
          if (stamp < last_cloud_stamp_) {
            pending_.reset();poses_.clear();last_cloud_stamp_=stamp;observation_stamp_=0;reason_="CLOUD_TIME_REGRESSION";
          }
          return;
        }
        last_cloud_stamp_ = stamp; pending_ = msg; cloud_receipt_ = Steady::now();
        // PX4's DDS deserializer subtracts the Agent/system clock offset.
        // Never send Gazebo /clock directly as the DDS timestamp.
        const double age = std::max(0., (now().nanoseconds()-stamp)*1e-9);
        wire_stamp_ = static_cast<uint64_t>(std::max<int64_t>(1, system_clock_.now().nanoseconds()/1000-static_cast<int64_t>(age*1e6)));
        process();
      });
    manual_sub_ = create_subscription<Manual>(px4_collision_assist::versioned_px4_topic<Manual>(ns_, "/fmu/out/manual_control_setpoint"), sensor,
      [this](Manual::ConstSharedPtr msg){ manual_ = *msg; manual_receipt_ = Steady::now(); ++manual_messages_; });
    constraints_sub_ = create_subscription<Constraints>(px4_collision_assist::unversioned_px4_topic(ns_, "/fmu/out/collision_constraints"), sensor,
      [this](Constraints::ConstSharedPtr msg){
        constraints_ = *msg; constraints_receipt_ = Steady::now();
        if (!finiteConstraints(*msg)) ++invalid_feedback_messages_;
      });
    vehicle_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      px4_collision_assist::versioned_px4_topic<px4_msgs::msg::VehicleStatus>(ns_, "/fmu/out/vehicle_status"), sensor,
      [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr msg){
        const bool was_active = positionModeActive();
        nav_state_ = msg->nav_state;
        vehicle_receipt_ = Steady::now();
        const bool active = positionModeActive();
        if (position_mode_only_ && (!active || !was_active)) {
          // Never carry queued scans or old observations across a flight mode
          // transition or a stale-status recovery. Keep the short odom bracket.
          clearObservations();
          reason_ = active ? "POSITION_WAIT_FRESH_SCAN" : "MANUAL_ASSIST_DISABLED_NOT_POSITION";
        }
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]{ process(); });
    status_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]{ status(); });
    distances_.fill(mo::unknown);
    parameter_callback_ = add_on_set_parameters_callback([this](const auto &parameters){ return updateParameters(parameters); });
    RCLCPP_INFO(get_logger(), "Raw cloud -> %s; horizontal PX4 Collision Prevention, mode policy=%s, no flight-mode or PX4 parameter writes",
      output_topic_.c_str(), position_mode_only_ ? "POSITION_ONLY" : "LEGACY_UNCONDITIONAL");
  }
private:
  static int64_t stampNs(const builtin_interfaces::msg::Time &t) {
    return t.sec < 0 || t.nanosec >= 1000000000U ? -1 : int64_t(t.sec)*1000000000LL+t.nanosec;
  }
  static double age(Steady::time_point t) { return std::chrono::duration<double>(Steady::now()-t).count(); }
  bool positionModeActive() const {
    return age(vehicle_receipt_) < 1.0 &&
      nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
  }
  void clearObservations() {
    pending_.reset();
    observation_stamp_=0;
    observation_receipt_={};
    distances_.fill(mo::unknown);
    known_=accepted_=0;
    request_latch_.reset();
    motion_latch_.reset();
  }
  static bool finiteConstraints(const Constraints &message) {
    for (size_t i=0;i<2;++i)
      if (!std::isfinite(message.original_setpoint[i]) || !std::isfinite(message.adapted_setpoint[i])) return false;
    return true;
  }
  void warnClearance() {
    if (diagnostic_.clearance < config_.inflation_radius)
      RCLCPP_WARN(get_logger(), "ROS diagnostic clearance %.2fm is below body radius %.2fm; diagnostic uses at least body radius. PX4 CP_DIST must be checked separately.",
                  diagnostic_.clearance,config_.inflation_radius);
  }
  rcl_interfaces::msg::SetParametersResult updateParameters(const std::vector<rclcpp::Parameter> &parameters) {
    auto diagnostic = diagnostic_; double deadzone = deadzone_, visual = visualization_range_;
    rcl_interfaces::msg::SetParametersResult result; result.successful = false;
    try {
      for (const auto &parameter : parameters) {
        const auto &name = parameter.get_name();
        const double value = parameter.as_double();
        if (name == "diagnostic_clearance_m") diagnostic.clearance = value;
        else if (name == "diagnostic_delay_s") diagnostic.delay = value;
        else if (name == "diagnostic_deceleration_mps2") diagnostic.deceleration = value;
        else if (name == "direction_probe_half_angle_deg") diagnostic.probe_half_angle_deg = value;
        else if (name == "diagnostic_release_hysteresis_m") diagnostic.release_hysteresis = value;
        else if (name == "diagnostic_preview_s") diagnostic.preview = value;
        else if (name == "diagnostic_warning_horizon_s") diagnostic.warning_horizon = value;
        else if (name == "diagnostic_manual_speed_mps") diagnostic.manual_speed = value;
        else if (name == "stick_deadzone") deadzone = value;
        else if (name == "visualization_range_m") visual = value;
        else throw std::invalid_argument(name+" requires restarting the assist node");
      }
      diagnostic.validate();
      if (!std::isfinite(deadzone) || deadzone < 0 || deadzone >= 1 || !std::isfinite(visual) || visual <= 0 || visual > 650)
        throw std::invalid_argument("Invalid stick deadzone or visualization range");
      diagnostic_ = diagnostic; deadzone_ = deadzone; visualization_range_ = visual;
      request_latch_.reset(); motion_latch_.reset(); warnClearance(); result.successful = true;
    } catch (const std::exception &error) { result.reason = error.what(); }
    return result;
  }
  void odometry(const Odom &msg) {
    const auto &v = msg.pose.pose.orientation;
    Eigen::Quaterniond q(v.w, v.x, v.y, v.z);
    const int64_t stamp = stampNs(msg.header.stamp);
    if (msg.header.frame_id != odom_frame_ || msg.child_frame_id != "base_link" || stamp <= 0 ||
        !q.coeffs().allFinite() || q.norm() < .5 || q.norm() > 1.5) return;
    if (!poses_.empty() && stamp < poses_.back().stamp) {
      poses_.clear();pending_.reset();last_cloud_stamp_=0;observation_stamp_=0;reason_="ODOMETRY_TIME_REGRESSION";
    }
    if (!poses_.empty() && stamp == poses_.back().stamp) return;
    const auto &velocity = msg.twist.twist.linear;
    poses_.push_back({stamp, q.normalized(), {velocity.x, velocity.y, velocity.z}});
    while (poses_.size() > 300 || (poses_.size() > 1 && stamp-poses_.front().stamp > 2000000000LL)) poses_.pop_front();
    odom_receipt_ = Steady::now();
    if(pending_) process();
  }
  std::optional<Pose> at(int64_t stamp) const {
    for (size_t i = 0; i < poses_.size(); ++i) {
      if (poses_[i].stamp == stamp) return poses_[i];
      if (i && poses_[i-1].stamp < stamp && poses_[i].stamp > stamp) {
        const auto &a = poses_[i-1], &b = poses_[i];
        if ((b.stamp-a.stamp)*1e-9 > attitude_gap_) return std::nullopt;
        const double f = double(stamp-a.stamp)/(b.stamp-a.stamp);
        return Pose{stamp, a.q.slerp(f, b.q), (1-f)*a.velocity+f*b.velocity};
      }
    }
    return std::nullopt;
  }
  void process() {
    if (position_mode_only_ && !positionModeActive()) {
      // Missing/stale vehicle status is NOT evidence that PX4 is in Position.
      // No timer heartbeat, cached ray or "clear" packet is sent in OFFBOARD.
      if (pending_ || observation_stamp_) clearObservations();
      reason_ = "MANUAL_ASSIST_DISABLED_NOT_POSITION_OR_STALE_STATUS";
      return;
    }
    if (!pending_) return;
    const auto msg = pending_;
    const auto stamp = stampNs(msg->header.stamp);
    const double ros_age = (now().nanoseconds()-stamp)*1e-9;
    if (ros_age < -.02 || ros_age > timeout_ || age(cloud_receipt_) > timeout_) {
      pending_.reset(); reason_ = "STALE_CLOUD_OR_CLOCK"; return;
    }
    if (age(odom_receipt_) > timeout_) { reason_ = "WAIT_FRESH_ODOMETRY_ATTITUDE"; return; }
    const auto pose = at(stamp);
    if (!pose) { reason_ = "WAIT_ACQUISITION_ATTITUDE_BRACKET"; return; }
    if (count_publishers(odom_topic_) > 1 || count_publishers(cloud_topic_) > 1) {
      pending_.reset(); reason_ = "SENSOR_OR_ODOMETRY_PUBLISHER_CONFLICT"; return;
    }
    if (count_publishers(output_topic_) > 1) { pending_.reset(); reason_ = "OBSTACLE_PUBLISHER_CONFLICT"; return; }
    const auto processing_started=Steady::now();
    bridge_wait_ms_=age(cloud_receipt_)*1000.;
    pending_.reset();
    std::array<size_t, 3> offsets{};
    const std::array<std::string, 3> names{"x", "y", "z"};
    bool layout = msg->point_step >= 12 && msg->width && msg->height &&
      uint64_t(msg->row_step) >= uint64_t(msg->width)*msg->point_step &&
      uint64_t(msg->row_step)*msg->height <= msg->data.size();
    for (size_t i = 0; i < names.size(); ++i) {
      const auto found = std::find_if(msg->fields.begin(), msg->fields.end(), [&](const auto &f){return f.name == names[i];});
      if (found == msg->fields.end() || found->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
          found->count != 1 || uint64_t(found->offset)+sizeof(float) > msg->point_step) layout = false;
      else offsets[i] = found->offset;
    }
    if (!layout) { reason_ = "INVALID_POINTCLOUD_LAYOUT"; return; }
    size_t ray_offset=0;
    if(use_ray_evidence_) {
      const auto field=std::find_if(msg->fields.begin(),msg->fields.end(),[](const auto &f){return f.name=="ray_return";});
      if(field==msg->fields.end() || field->datatype!=sensor_msgs::msg::PointField::UINT8 ||
         field->count!=1 || field->offset>=msg->point_step) {reason_="MISSING_EXPLICIT_RAY_EVIDENCE";return;}
      ray_offset=field->offset;
    }
    const auto level = mo::levelFrdFromFlu(pose->q);
    mo::Projection projection(config_);
    ++projection_scans_;
    const uint16_t endian = 1; const bool little = *reinterpret_cast<const uint8_t *>(&endian) == 1;
    for (uint32_t row = 0; row < msg->height; ++row) for (uint32_t col = 0; col < msg->width; ++col) {
      Eigen::Vector3d point;
      for (size_t axis = 0; axis < 3; ++axis) {
        std::array<uint8_t, sizeof(float)> bytes;
        const size_t offset = size_t(row)*msg->row_step+size_t(col)*msg->point_step+offsets[axis];
        std::memcpy(bytes.data(), msg->data.data()+offset, sizeof(float));
        if (msg->is_bigendian == little) std::reverse(bytes.begin(), bytes.end());
        float value; std::memcpy(&value, bytes.data(), sizeof(value)); point[axis] = value;
      }
      if(use_ray_evidence_) {
        const auto kind=msg->data[size_t(row)*msg->row_step+size_t(col)*msg->point_step+ray_offset];
        if(kind==1 || kind==2) projection.addRay(point,kind==1,body_sensor_,level);
      } else projection.addObservedReturn(point, body_sensor_, level, use_hit_path_evidence_);
    }
    direct_obstacle_sectors_ = projection.known();
    full_cloud_sectors_ = projection.returnCoverage();
    valid_return_points_ = projection.valid_return_points;
    if(use_ray_evidence_ || use_hit_path_evidence_) projection.finishRays();
    path_filled_sectors_ = projection.path_filled_sectors;
    no_return_filled_sectors_ = projection.no_return_filled_sectors;
    valid_no_return_rays_ = projection.valid_no_return_rays;
    ray_observed_=projection.rayObserved();
    distances_ = projection.distances; accepted_ = projection.accepted_points; known_ = projection.known();
    if (!known_) { reason_ = "NO_OBSERVED_HORIZONTAL_SECTORS"; return; }
    px4_msgs::msg::ObstacleDistance output;
    output.timestamp = wire_stamp_; output.frame = output.MAV_FRAME_BODY_FRD;
    output.sensor_type = output.MAV_DISTANCE_SENSOR_LASER;
    output.increment = 5.f; output.angle_offset = 0.f;
    output.min_distance = static_cast<uint16_t>(std::floor(config_.range_min*100.));
    output.max_distance = static_cast<uint16_t>(std::ceil(config_.range_max*100.));
    output.distances = distances_;
    // Recheck receipt freshness after processing a potentially large cloud.
    if (position_mode_only_ && !positionModeActive()) {
      clearObservations(); reason_="MANUAL_ASSIST_DISABLED_NOT_POSITION_OR_STALE_STATUS"; return;
    }
    pub_->publish(output);
    published_++; observation_receipt_ = cloud_receipt_; observation_stamp_ = stamp;
    level_body_ = level; reason_ = "OBSERVATIONS_PUBLISHED";
    const auto r = pose->q.toRotationMatrix(); const double yaw = std::atan2(r(1,0),r(0,0));
    velocity_ = Eigen::Vector3d(1.,-1.,-1.).asDiagonal()*Eigen::AngleAxisd(-yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix()*pose->velocity;
    bridge_processing_ms_=std::chrono::duration<double,std::milli>(Steady::now()-processing_started).count();
    acquisition_to_publish_s_=std::max(0.,(now().nanoseconds()-stamp)*1e-9);
  }
  void status() {
    const double acquisition_age = observation_stamp_ ? (now().nanoseconds()-observation_stamp_)*1e-9 : INFINITY;
    const bool output_enabled = !position_mode_only_ || positionModeActive();
    const bool fresh = output_enabled && observation_stamp_ > 0 &&
      age(observation_receipt_) <= timeout_ && acquisition_age >= -.02 && acquisition_age <= timeout_;
    const bool feedback = age(constraints_receipt_) < .3;
    const bool feedback_valid = feedback && finiteConstraints(constraints_);
    bool limited = false;
    if (feedback_valid) for (size_t i=0;i<2;++i)
      limited |= std::abs(constraints_.original_setpoint[i]-constraints_.adapted_setpoint[i]) > .05;
    const std::string feedback_state = !feedback ? "FEEDBACK_ABSENT" :
      (!feedback_valid ? "INVALID_NONFINITE_SETPOINT" : (limited ? "CONSTRAINING" : "FINITE_FEEDBACK"));
    if (feedback && !feedback_valid)
      RCLCPP_ERROR_THROTTLE(get_logger(), system_clock_, 2000,
        "PX4 Collision Prevention returned a nonfinite setpoint. Clear sensor rays do not imply a healthy controller. Land and restart with the corrected PX4 build; the bridge will not change flight modes.");
    nlohmann::json detail = {{"reason",reason_},{"observations_fresh",fresh},{"known_sectors",known_},
      {"pipeline_state",fresh ? "OBSERVATIONS_FRESH" : (observation_stamp_ ? "OBSERVATIONS_STALE" : "WAIT_OBSERVATIONS")},
      {"unknown_sectors",mo::sectors-known_},{"accepted_points",accepted_},{"published_scans",published_},
      {"explicit_ray_evidence",use_ray_evidence_},{"ray_observed_sectors",ray_observed_},
      {"hit_path_evidence",!use_ray_evidence_ && use_hit_path_evidence_},
      {"full_cloud_sectors",full_cloud_sectors_},{"valid_return_points",valid_return_points_},
      {"direct_obstacle_sectors",direct_obstacle_sectors_},{"path_filled_sectors",path_filled_sectors_},
      {"no_return_filled_sectors",no_return_filled_sectors_},{"valid_no_return_rays",valid_no_return_rays_},
      {"native_feedback_fresh",feedback},{"native_setpoint_modified",feedback && limited},
      {"native_feedback_valid",feedback_valid},{"native_feedback_state",feedback_state},
      {"native_invalid_feedback_messages",invalid_feedback_messages_},
      {"vertical_avoidance",false},{"intent_reference","body_heading_approximate"},
      {"corridor_mode",!config_.angular_inflation},{"angular_inflation",config_.angular_inflation},
      {"manual_input_fresh",age(manual_receipt_) < .3}, {"manual_input_valid",manual_.valid},
      {"manual_messages",manual_messages_},
      {"vehicle_status_fresh",age(vehicle_receipt_) < 1.}, {"nav_state",nav_state_},
      {"position_mode",positionModeActive()},
      {"assist_policy",position_mode_only_ ? "POSITION_ONLY" : "LEGACY_UNCONDITIONAL"},
      {"assist_output_enabled",output_enabled},
      {"assist_runtime_state",!output_enabled?"STANDBY":fresh?"ACTIVE":"WAIT_FRESH_SCAN"},
      {"projection_scans",projection_scans_},{"standby_dropped_scans",standby_dropped_scans_},
      {"assist_disabled_reason",output_enabled ? "" : "NOT_POSITION_OR_STALE_VEHICLE_STATUS"},
      {"configured_diagnostic_clearance_m",diagnostic_.clearance},
      {"body_radius_m",config_.inflation_radius},
      {"configured_surface_clearance_m",std::max(0.,diagnostic_.clearance-config_.inflation_radius)},
      {"effective_diagnostic_clearance_m",std::max(diagnostic_.clearance,config_.inflation_radius)},
      {"clearance_below_body_radius",diagnostic_.clearance < config_.inflation_radius},
      {"px4_parameters_verified",false},
      {"cloud_age_s",std::isfinite(acquisition_age) ? nlohmann::json(std::max(0.,acquisition_age)) : nlohmann::json(nullptr)},
      {"bridge_wait_ms",bridge_wait_ms_>=0?nlohmann::json(bridge_wait_ms_):nlohmann::json(nullptr)},
      {"bridge_processing_ms",bridge_processing_ms_>=0?nlohmann::json(bridge_processing_ms_):nlohmann::json(nullptr)},
      {"acquisition_to_publish_s",acquisition_to_publish_s_>=0?nlohmann::json(acquisition_to_publish_s_):nlohmann::json(nullptr)},
      {"diagnostic_preview_s",diagnostic_.preview},{"diagnostic_manual_speed_mps",diagnostic_.manual_speed},
      {"early_warning",false},{"early_warning_state",fresh?"NO_HORIZONTAL_REQUEST_OR_MOTION":"NO_FRESH_OBSERVATIONS"},
      {"motion_assessment","NO_HORIZONTAL_MOTION"},
      {"direction_assessment","NO_VALID_RC"}};
    detail["native_original_setpoint"] = feedback ? nlohmann::json(constraints_.original_setpoint) : nlohmann::json(nullptr);
    detail["native_adapted_setpoint"] = feedback ? nlohmann::json(constraints_.adapted_setpoint) : nlohmann::json(nullptr);
    auto assess_warning=[&](const mo::DirectionProbe &probe,double requested_speed) {
      const auto warning=mo::earlyWarning(probe,requested_speed,diagnostic_,config_.inflation_radius);
      detail["early_warning"]=warning.active;detail["early_warning_state"]=warning.state;
      detail["early_warning_distance_m"]=warning.distance;
      detail["time_to_clearance_s"]=std::isfinite(warning.time_to_clearance)?nlohmann::json(warning.time_to_clearance):nlohmann::json(nullptr);
    };
    if (!fresh) { request_latch_.reset(); motion_latch_.reset(); detail["motion_assessment"] = "NO_FRESH_OBSERVATIONS"; }
    else if (velocity_.allFinite() && velocity_.head<2>().norm() > .1) {
      const double angle = std::atan2(velocity_.y(),velocity_.x());
      const auto probe = mo::probeDirection(distances_,angle,velocity_.head<2>(),diagnostic_,config_.inflation_radius);
      detail["motion_assessment"] = motion_latch_.assess(probe,angle,diagnostic_.release_hysteresis);
      detail["motion_direction_deg"] = angle*180/mo::pi;
      detail["motion_coverage_ratio"] = probe.coverage();
      if (probe.known) detail["motion_distance_m"] = probe.nearest;
      assess_warning(probe,probe.closing);
    } else if (!velocity_.allFinite()) detail["motion_assessment"] = "VELOCITY_UNAVAILABLE";
    if (age(manual_receipt_) < .3 && manual_.valid && std::isfinite(manual_.pitch) && std::isfinite(manual_.roll)) {
      const Eigen::Vector2d stick(manual_.pitch,manual_.roll);
      detail["stick_forward_right"] = {stick.x(),stick.y()};
      if (stick.norm() < deadzone_) detail["direction_assessment"] = "NO_HORIZONTAL_REQUEST";
      else {
        const double angle = std::atan2(stick.y(),stick.x());
        detail["requested_direction_deg"] = angle*180/mo::pi;
        if (!fresh) detail["direction_assessment"] = "NO_FRESH_OBSERVATIONS";
        else if (!velocity_.allFinite()) detail["direction_assessment"] = "VELOCITY_UNAVAILABLE";
        else {
          const auto probe = mo::probeDirection(distances_,angle,velocity_.head<2>(),diagnostic_,config_.inflation_radius);
          if (probe.known) detail["direction_distance_m"] = probe.nearest;
          detail["diagnostic_stopping_distance_m"] = probe.stopping;
          detail["direction_coverage_ratio"] = probe.coverage();
          detail["direction_assessment"] = request_latch_.assess(probe,angle,diagnostic_.release_hysteresis);
          const double requested_speed=diagnostic_.manual_speed*std::min(1.,stick.norm());
          detail["requested_speed_estimate_mps"]=requested_speed;
          assess_warning(probe,requested_speed);
        }
      }
    }
    std_msgs::msg::String message; message.data = detail.dump(); status_pub_->publish(message);
    if (markers_pub_->get_subscription_count() + markers_pub_->get_intra_process_subscription_count() > 0)
      markers(fresh,detail);
  }
  void markers(bool fresh,const nlohmann::json &detail) {
    if (!markers_pub_->get_subscription_count()) return;
    using Marker = visualization_msgs::msg::Marker;
    visualization_msgs::msg::MarkerArray array;
    Marker clear; clear.header.frame_id = "base_link"; clear.action = Marker::DELETEALL; array.markers.push_back(clear);
    auto point = [this](const Eigen::Vector3d &p) {
      const Eigen::Vector3d body = level_body_.transpose()*p;
      geometry_msgs::msg::Point out; out.x = body.x(); out.y = body.y(); out.z = body.z(); return out;
    };
    auto line = [](int id) {
      Marker m; m.header.frame_id = "base_link"; m.ns = "manual_assist"; m.id = id;
      m.action = Marker::ADD; m.type = Marker::LINE_STRIP; m.pose.orientation.w = 1.; m.scale.x = .035;
      m.color.a = 1.; m.lifetime = rclcpp::Duration::from_seconds(.5); return m;
    };
    for (size_t i=0;i<mo::sectors;++i) {
      auto m = line(int(i)); const bool known = fresh && distances_[i] != mo::unknown;
      const double distance = known ? distances_[i]*.01 : config_.inflation_radius+.15;
      if (known) {
        const double a = i*2*mo::pi/mo::sectors;
        const double closing = velocity_.allFinite() ? std::max(0.,velocity_.head<2>().dot(Eigen::Vector2d(std::cos(a),std::sin(a)))) : 0.;
        const double stop = mo::stoppingDistance(closing,diagnostic_,config_.inflation_radius);
        double expected_closing=closing;
        if(age(manual_receipt_)<.3&&manual_.valid&&std::isfinite(manual_.pitch)&&std::isfinite(manual_.roll)) {
          const Eigen::Vector2d stick(manual_.pitch,manual_.roll);
          if(stick.norm()>=deadzone_) expected_closing=std::max(expected_closing,
            diagnostic_.manual_speed*std::min(1.,stick.norm())*std::max(0.,stick.normalized().dot(Eigen::Vector2d(std::cos(a),std::sin(a)))));
        }
        const double warning=mo::warningDistance(expected_closing,diagnostic_,config_.inflation_radius);
        if (distance <= stop) m.color.r = 1.;
        else { m.color.g = 1.; if (distance <= std::max(warning,stop+diagnostic_.release_hysteresis)) m.color.r = 1.; }
      } else { m.color.r = m.color.g = m.color.b = .4; m.color.a = .6; }
      for (int k=0;k<=4;++k) {
        const double a = (i+(k-2)*.25)*2*mo::pi/mo::sectors;
        const double r = std::min(distance,visualization_range_);
        m.points.push_back(point({r*std::cos(a),r*std::sin(a),0.}));
      }
      array.markers.push_back(m);
    }
    auto ring = line(80); ring.color.b = 1.; ring.scale.x = .025;
    for (int k=0;k<=72;++k) {
      const double a=k*2*mo::pi/72, r=std::max(diagnostic_.clearance,config_.inflation_radius);
      ring.points.push_back(point({r*std::cos(a),r*std::sin(a),0.}));
    }
    array.markers.push_back(ring);
    auto arrow = [&](int id,const Eigen::Vector2d &direction,float red,float green,float blue) {
      auto m = line(id); m.type = Marker::ARROW; m.scale.x = .06; m.scale.y = .12; m.scale.z = .2;
      m.color.r = red; m.color.g = green; m.color.b = blue;
      m.points = {point({0,0,-.1}),point({direction.x(),direction.y(),-.1})}; array.markers.push_back(m);
    };
    if (age(manual_receipt_) < .3 && manual_.valid && std::isfinite(manual_.pitch) && std::isfinite(manual_.roll)) {
      const Eigen::Vector2d request(manual_.pitch,manual_.roll);
      if (request.norm() >= deadzone_) arrow(81,1.8*request,0.f,1.f,1.f);
    }
    if (velocity_.allFinite() && velocity_.head<2>().norm() > .1) {
      const Eigen::Vector2d v=velocity_.head<2>(); arrow(82,v.normalized()*std::min(2.,v.norm()),1.f,0.f,1.f);
    }
    auto text = line(83); text.type = Marker::TEXT_VIEW_FACING; text.scale.z = .22;
    text.color.r = text.color.g = text.color.b = 1.; text.pose.position = point({0,0,-1.});
    text.text = "RC: "+detail.at("direction_assessment").get<std::string>()+"\nMotion: "+detail.at("motion_assessment").get<std::string>()+
      "\nObserved "+std::to_string(fresh ? known_ : 0)+"/72; PX4 "+
      detail.at("native_feedback_state").get<std::string>()+
      "\nCentre clearance "+std::to_string(diagnostic_.clearance).substr(0,4)+"m; outer "+
      std::to_string(std::max(0.,diagnostic_.clearance-config_.inflation_radius)).substr(0,4)+"m; PX4 CP_DIST not verified";
    text.text +=
      "\nCloud "+std::to_string(fresh ? full_cloud_sectors_ : 0)+"/72; hits "+
      std::to_string(fresh ? direct_obstacle_sectors_ : 0)+"; paths +"+
      std::to_string(fresh ? path_filled_sectors_ : 0);
    if (!config_.angular_inflation) text.text += "\nRadial bins; CP_CORRIDOR=1 required";
    if (use_ray_evidence_) text.text += "\nNo-return supported "+
      std::to_string(fresh ? no_return_filled_sectors_ : 0)+"/72";
    text.text += "\nWarning "+detail.at("early_warning_state").get<std::string>()+
      "; preview "+std::to_string(diagnostic_.preview).substr(0,4)+"s";
    if (diagnostic_.clearance < config_.inflation_radius) text.text += "\nDiagnostic clearance below body radius";
    if (detail.at("native_feedback_fresh").get<bool>() && !detail.at("native_feedback_valid").get<bool>()) {
      text.color.g = text.color.b = 0.;
      text.text += "\nPX4 controller fault: land and restart corrected PX4";
    }
    array.markers.push_back(text); markers_pub_->publish(array);
  }
  mo::Config config_; Eigen::Isometry3d body_sensor_;
  bool use_ray_evidence_=false, use_hit_path_evidence_=true, position_mode_only_=true;
  size_t ray_observed_=0, full_cloud_sectors_=0, direct_obstacle_sectors_=0,
    path_filled_sectors_=0, valid_return_points_=0,
    no_return_filled_sectors_=0, valid_no_return_rays_=0;
  std::string ns_,cloud_topic_,odom_topic_,odom_frame_,output_topic_,reason_="WAIT_CLOUD";
  std::vector<std::string> frames_; std::deque<Pose> poses_; Cloud::ConstSharedPtr pending_;
  mo::Distances distances_; Eigen::Vector3d velocity_=Eigen::Vector3d::Zero();
  double timeout_,attitude_gap_,deadzone_,visualization_range_;
  double bridge_wait_ms_=-1.,bridge_processing_ms_=-1.,acquisition_to_publish_s_=-1.;
  mo::DiagnosticConfig diagnostic_; mo::RiskLatch request_latch_,motion_latch_;
  Eigen::Matrix3d level_body_=Eigen::Vector3d(1.,-1.,-1.).asDiagonal();
  size_t known_=0,accepted_=0,published_=0,manual_messages_=0,invalid_feedback_messages_=0;
  uint64_t projection_scans_=0,standby_dropped_scans_=0;
  int64_t last_cloud_stamp_=0; uint64_t wire_stamp_=0;
  Steady::time_point cloud_receipt_{},odom_receipt_{},manual_receipt_{},constraints_receipt_{},observation_receipt_{};
  int64_t observation_stamp_=0;
  Steady::time_point vehicle_receipt_{}; uint8_t nav_state_=UINT8_MAX;
  Manual manual_; Constraints constraints_; rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_; rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<Manual>::SharedPtr manual_sub_; rclcpp::Subscription<Constraints>::SharedPtr constraints_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_sub_;
  rclcpp::Publisher<px4_msgs::msg::ObstacleDistance>::SharedPtr pub_; rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::TimerBase::SharedPtr timer_,status_timer_;
};

#ifndef MANUAL_COLLISION_ASSIST_TEST
int main(int argc,char **argv) {
  rclcpp::init(argc,argv); rclcpp::spin(std::make_shared<ManualCollisionAssist>()); rclcpp::shutdown(); return 0;
}
#endif
