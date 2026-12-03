// MB-01A: independent FAST-LIO2 -> PX4 EKF2 external-vision odometry.
// Intentionally NEVER subscribes to /ego/odom, PX4 VehicleOdometry, or a map
// correction. Map relocalization must not feed back into the flight estimator.
#include <algorithm>
#include <cmath>
#include <chrono>
#include <iostream>
#include <vector>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <stdexcept>

#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "px4_slam_ego_bridge/lio_ev_transform.hpp"
#include "px4_slam_ego_bridge/px4_topics.hpp"

using std::placeholders::_1;
using px4_slam_ego_bridge::lio_ev::baseInLio;
using px4_slam_ego_bridge::lio_ev::enuFluToNedFrd;
using px4_slam_ego_bridge::lio_ev::enuToNed;
using px4_slam_ego_bridge::lio_ev::gravityLevelingRotation;
using px4_slam_ego_bridge::lio_ev::mount;
using px4_slam_ego_bridge::lio_ev::rotationDistance;

class LioPx4EvBridge final : public rclcpp::Node {
public:
  LioPx4EvBridge() : Node("lio_px4_ev_bridge") {
    static_assert(px4_msgs::msg::VehicleOdometry::MESSAGE_VERSION == 0,
                  "Expected PX4 v1.17 VehicleOdometry v0");
    const auto ns = declare_parameter<std::string>("px4_namespace", "uav_1");
    input_topic_ = declare_parameter<std::string>("lio_odom_topic", "/Odometry");
    const auto tracking_topic = declare_parameter<std::string>(
        "tracking_status_topic", "/fastlio/tracking_status");
    source_world_ = declare_parameter<std::string>("lio_world_frame", "camera_init");
    source_body_ = declare_parameter<std::string>("lio_body_frame", "body");
    // PX4 v1.17 EKF2 deliberately keeps yaw_align=false for POSE_FRAME_FRD.
    // In a GNSS/magnetometer-denied site, the single fixed LIO world frame
    // defines a local navigation NED convention after ENU->NED conversion.
    // This is NOT geographic north and must not be mixed with GPS/magnetic
    // absolute headings. Keep FRD available for external users.
    pose_frame_mode_ = declare_parameter<std::string>("pose_frame_mode", "frd");
    // Calibrate once, while stationary, using independent LiDAR IMU specific
    // force. Never derive gravity leveling from EKF2/PX4 attitude: that would
    // create a position/attitude feedback dependency.
    gravity_align_mode_ = declare_parameter<std::string>("gravity_align_mode", "off");
    gravity_imu_topic_ = declare_parameter<std::string>("gravity_imu_topic", "/sim/imu");
    gravity_min_samples_ = declare_parameter<int>("gravity_min_samples", 200);
    gravity_min_duration_s_ = declare_parameter<double>("gravity_min_duration_s", 1.5);
    gravity_max_tilt_rad_ = declare_parameter<double>("gravity_max_tilt_rad", 0.35);
    sigma_pos_ = declare_parameter<double>("position_sigma_m", 0.20);
    sigma_roll_pitch_ = declare_parameter<double>("roll_pitch_sigma_rad", 0.15);
    sigma_yaw_ = declare_parameter<double>("yaw_sigma_rad", 0.15);
    max_age_s_ = declare_parameter<double>("max_sample_age_s", 0.25);
    max_speed_ = declare_parameter<double>("max_lio_speed_mps", 6.0);
    max_angle_rate_ = declare_parameter<double>("max_lio_angle_rate_rad_s", 4.0);
    stable_samples_ = declare_parameter<int>("stable_samples", 5);
    max_armed_xy_reset_m_ = declare_parameter<double>("max_armed_xy_reset_m", 0.5);
    max_armed_z_reset_m_ = declare_parameter<double>("max_armed_z_reset_m", 0.4);
    max_armed_ev_gap_s_ = declare_parameter<double>("max_armed_ev_gap_s", 0.35);
    const auto body = declare_parameter<std::vector<double>>(
        "base_to_lio_body", {0.08, 0.0, 0.08, 0.0, 0.122173048, 0.0});
    if ((pose_frame_mode_ != "frd" && pose_frame_mode_ != "local_ned") ||
        (gravity_align_mode_ != "off" && gravity_align_mode_ != "stationary_imu") ||
        gravity_min_samples_ < 100 || gravity_min_duration_s_ < 0.5 ||
        gravity_min_duration_s_ > 10.0 || gravity_max_tilt_rad_ <= 0.0 ||
        gravity_max_tilt_rad_ > 0.7 || !std::isfinite(gravity_max_tilt_rad_) ||
        body.size() != 6 || stable_samples_ < 3 || !(sigma_pos_ > 0) ||
        !(sigma_roll_pitch_ > 0) || !(sigma_yaw_ > 0) ||
        !(max_age_s_ > 0 && max_age_s_ <= 0.5) ||
        !(max_speed_ > 0) || !(max_angle_rate_ > 0) ||
        !std::isfinite(max_armed_xy_reset_m_) || max_armed_xy_reset_m_ <= 0.0 ||
        !std::isfinite(max_armed_z_reset_m_) || max_armed_z_reset_m_ <= 0.0 ||
        !std::isfinite(max_armed_ev_gap_s_) || max_armed_ev_gap_s_ < 0.2 ||
        max_armed_ev_gap_s_ > 1.0) {
      throw std::invalid_argument("Invalid LIO EV bridge configuration");
    }
    for (const double value : body) if (!std::isfinite(value))
      throw std::invalid_argument("Nonfinite LIO/body mount");
    base_to_imu_ = mount(body[0], body[1], body[2], body[3], body[4], body[5]);
    output_topic_ = px4_slam_ego_bridge::unversioned_topic(
        ns, "/fmu/in/vehicle_visual_odometry");
    output_ = create_publisher<px4_msgs::msg::VehicleOdometry>(
        output_topic_, rclcpp::SensorDataQoS().keep_last(10));
    status_ = create_publisher<std_msgs::msg::String>(
        "/lio/px4_ev_bridge_status", rclcpp::QoS(1).reliable().transient_local());
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        input_topic_, rclcpp::SensorDataQoS().keep_last(50),
        std::bind(&LioPx4EvBridge::onOdom, this, _1));
    tracking_sub_ = create_subscription<std_msgs::msg::String>(
        tracking_topic, rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&LioPx4EvBridge::onTracking, this, _1));
    if (gravity_align_mode_ == "stationary_imu") {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          gravity_imu_topic_, rclcpp::SensorDataQoS().keep_last(100),
          std::bind(&LioPx4EvBridge::onImu, this, _1));
    }
    // Observe the flight estimator resets independently of /Odometry. A
    // violation removes mission authorization, but MUST NOT kill the healthy
    // LIO->EV stream while PX4 is airborne in manual Position mode.
    vehicle_status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
        px4_slam_ego_bridge::versioned_topic<px4_msgs::msg::VehicleStatus>(ns, "/fmu/out/vehicle_status"),
        rclcpp::SensorDataQoS(), [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr msg) {
          armed_ = msg->arming_state == msg->ARMING_STATE_ARMED;
          vehicle_status_receipt_ = std::chrono::steady_clock::now();
        });
    position_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        px4_slam_ego_bridge::versioned_topic<px4_msgs::msg::VehicleLocalPosition>(ns, "/fmu/out/vehicle_local_position"),
        rclcpp::SensorDataQoS(), [this](px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg) {
          if (have_ekf_counters_) {
            const bool xy_changed = msg->xy_reset_counter != last_xy_reset_;
            const bool z_changed = msg->z_reset_counter != last_z_reset_;
            const double xy_delta = std::hypot(double(msg->delta_xy[0]), double(msg->delta_xy[1]));
            const double z_delta = std::abs(double(msg->delta_z));
            const bool armed_fresh = armed_ &&
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now()-vehicle_status_receipt_).count() < 1.0;
            if (armed_fresh && ((xy_changed && (!std::isfinite(xy_delta) || xy_delta > max_armed_xy_reset_m_)) ||
                                (z_changed && (!std::isfinite(z_delta) || z_delta > max_armed_z_reset_m_)))) {
              safety_fault_latched_ = true;
              RCLCPP_ERROR(get_logger(),
                "EKF_RESET_IN_FLIGHT: xy=%u->%u z=%u->%u delta_xy=%.3fm delta_z=%.3fm; "
                "mission gate CLOSED; EV stream remains active for controlled recovery",
                unsigned(last_xy_reset_), unsigned(msg->xy_reset_counter),
                unsigned(last_z_reset_), unsigned(msg->z_reset_counter), xy_delta, z_delta);
              report();
            }
          }
          last_xy_reset_ = msg->xy_reset_counter;
          last_z_reset_ = msg->z_reset_counter;
          have_ekf_counters_ = true;
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(500),
                               std::bind(&LioPx4EvBridge::report, this));
    RCLCPP_WARN(get_logger(),
      "GNSSLESS_LIO_EV: %s -> %s; pose_frame_mode=%s gravity_align=%s imu_topic=%s; "
      "external pose only, no PX4 odom feedback. Requires fixed GNSS-free local frame.",
      input_topic_.c_str(), output_topic_.c_str(), pose_frame_mode_.c_str(),
      gravity_align_mode_.c_str(), gravity_imu_topic_.c_str());
    reason_ = "WAIT_LIO_TRACKING";
    report();
  }

private:
  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    if (gravity_alignment_locked_) return;
    const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
    const Eigen::Vector3d acc(msg->linear_acceleration.x, msg->linear_acceleration.y,
                              msg->linear_acceleration.z);
    const Eigen::Vector3d gyr(msg->angular_velocity.x, msg->angular_velocity.y,
                              msg->angular_velocity.z);
    const double norm = acc.norm();
    // The IMU must report specific force including gravity and be physically
    // motionless. A moving/rotating craft cannot qualify a leveling reference.
    if (stamp <= 0 || !acc.allFinite() || !gyr.allFinite() ||
        norm < 8.5 || norm > 11.0 || gyr.norm() > 0.05 ||
        (last_gravity_imu_stamp_ns_ && stamp <= last_gravity_imu_stamp_ns_)) {
      gravity_samples_ = 0;
      gravity_start_stamp_ns_ = 0;
      gravity_sum_.setZero();
      gravity_sq_norm_sum_ = 0;
      last_gravity_imu_stamp_ns_ = 0;
      return;
    }
    if (gravity_samples_ && (stamp - last_gravity_imu_stamp_ns_) > 100000000LL) {
      gravity_samples_ = 0;
      gravity_start_stamp_ns_ = 0;
      gravity_sum_.setZero();
      gravity_sq_norm_sum_ = 0;
    }
    last_gravity_imu_stamp_ns_ = stamp;
    if (!gravity_samples_) gravity_start_stamp_ns_ = stamp;
    ++gravity_samples_;
    gravity_sum_ += acc;
    gravity_sq_norm_sum_ += acc.squaredNorm();
    if (gravity_samples_ >= gravity_min_samples_ &&
        double(stamp - gravity_start_stamp_ns_) * 1e-9 >= gravity_min_duration_s_) {
      const Eigen::Vector3d mean = gravity_sum_ / double(gravity_samples_);
      const double variance = std::max(0.0,
          gravity_sq_norm_sum_ / double(gravity_samples_) - mean.squaredNorm());
      if (std::sqrt(variance) < 0.30 && mean.norm() > 9.0 && mean.norm() < 10.5) {
        static_specific_force_imu_ = mean;
        gravity_samples_ready_ = true;
      } else {
        gravity_samples_ = 0;
        gravity_start_stamp_ns_ = 0;
        gravity_sum_.setZero();
        gravity_sq_norm_sum_ = 0;
        gravity_samples_ready_ = false;
      }
    }
  }

  void onTracking(const std_msgs::msg::String::SharedPtr msg) {
    const bool healthy = msg->data == "TRACKING_OK";
    if (healthy != lio_healthy_) {
      stable_ = 0;
      have_last_pose_ = false;
    }
    lio_healthy_ = healthy;
    if (!fault_latched_) reason_ = healthy ? "WAIT_STABLE_LIO" : "LIO_" + msg->data;
  }

  void fail(const std::string &reason, bool latch = false) {
    reason_ = reason;
    stable_ = 0;
    if (latch) {
      fault_latched_ = true;
      RCLCPP_ERROR(get_logger(), "LIO_EV_FAULT_LATCHED: %s; disarm and restart after diagnosis",
                   reason.c_str());
    }
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    if (fault_latched_ || !lio_healthy_) return;
    if (count_publishers(output_topic_) != 1) {
      fail("MULTIPLE_PX4_EV_PUBLISHERS_RESTART_REQUIRED", true);
      return;
    }
    const auto sample_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    const auto now_ns = now().nanoseconds();
    if (msg->header.frame_id != source_world_ || msg->child_frame_id != source_body_) {
      fail("LIO_FRAME_MISMATCH"); return;
    }
    if (sample_ns <= 0 || now_ns <= 0 || sample_ns > now_ns + 50000000LL ||
        now_ns - sample_ns > static_cast<int64_t>(max_age_s_ * 1e9)) {
      fail("LIO_CLOCK_OR_SAMPLE_STALE"); return;
    }
    if (last_seen_ns_ != 0 && sample_ns <= last_seen_ns_) {
      fail("LIO_TIMESTAMP_ROLLBACK", true); return;
    }
    const auto &p = msg->pose.pose.position;
    const auto &q = msg->pose.pose.orientation;
    const Eigen::Vector3d xyz(p.x, p.y, p.z);
    Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
    if (!xyz.allFinite() || !quat.coeffs().allFinite() ||
        std::abs(quat.norm() - 1.0) > .02) {
      fail("LIO_NONFINITE_OR_INVALID_POSE", true); return;
    }
    quat.normalize();
    Eigen::Isometry3d world_to_imu = Eigen::Isometry3d::Identity();
    world_to_imu.linear() = quat.toRotationMatrix();
    world_to_imu.translation() = xyz;
    Eigen::Isometry3d world_to_base = baseInLio(world_to_imu, base_to_imu_);
    if (gravity_align_mode_ == "stationary_imu") {
      if (!gravity_alignment_locked_) {
        if (!gravity_samples_ready_ || !last_gravity_imu_stamp_ns_ ||
            std::abs(double(sample_ns - last_gravity_imu_stamp_ns_)) > 200000000.0) {
          reason_ = "WAIT_STATIC_IMU_GRAVITY"; return;
        }
        const Eigen::Matrix3d correction = gravityLevelingRotation(
            world_to_imu.linear(), static_specific_force_imu_);
        const double angle = Eigen::AngleAxisd(correction).angle();
        if (!std::isfinite(angle) || angle > gravity_max_tilt_rad_) {
          fail("LIO_GRAVITY_LEVELING_OUT_OF_RANGE_RESTART_REQUIRED", true); return;
        }
        world_level_rotation_ = correction;
        gravity_leveling_rad_ = angle;
        gravity_alignment_locked_ = true;
        RCLCPP_INFO(get_logger(),
          "LIO_GRAVITY_LEVEL_LOCKED: correction_deg=%.3f; fixed until bridge restart; "
          "source_world unchanged, PX4 EV position and attitude both leveled",
          angle * 180.0 / 3.14159265358979323846);
      }
      world_to_base.linear() = world_level_rotation_ * world_to_base.linear();
      world_to_base.translation() = world_level_rotation_ * world_to_base.translation();
    }

    if (have_last_pose_) {
      const double dt = (sample_ns - last_seen_ns_) * 1e-9;
      if (dt > max_armed_ev_gap_s_ && armed_ &&
          std::chrono::duration<double>(std::chrono::steady_clock::now()-vehicle_status_receipt_).count() < 1.0 &&
          !safety_fault_latched_) {
        safety_fault_latched_ = true;
        RCLCPP_ERROR(get_logger(), "EV_INPUT_GAP_IN_FLIGHT: LIO sample gap %.3fs exceeds %.3fs; "
          "mission permission revoked, continuous LIO EV publication retained", dt, max_armed_ev_gap_s_);
      }
      if (dt > 1.0) { fail("LIO_SAMPLE_GAP_RESTART_REQUIRED", true); return; }
      const double translation = (world_to_base.translation()-last_base_.translation()).norm();
      const double rotation = rotationDistance(last_base_.linear(), world_to_base.linear());
      if (translation > 0.50 + max_speed_*dt ||
          rotation > 0.25 + max_angle_rate_*dt) {
        fail("LIO_POSE_DISCONTINUITY_RESTART_REQUIRED", true); return;
      }
      source_hz_ = 1.0 / dt;
    }
    last_seen_ns_ = sample_ns;
    last_base_ = world_to_base;
    have_last_pose_ = true;
    stable_ = std::min(stable_ + 1, stable_samples_);
    if (stable_ < stable_samples_) { reason_ = "WAIT_STABLE_LIO"; return; }

    const Eigen::Vector3d ned = enuToNed(world_to_base.translation());
    const Eigen::Quaterniond frd = enuFluToNedFrd(world_to_base.linear());
    if (!ned.allFinite() || !frd.coeffs().allFinite()) {
      fail("LIO_OUTPUT_NONFINITE", true); return;
    }
    const float nan = std::numeric_limits<float>::quiet_NaN();
    px4_msgs::msg::VehicleOdometry out{};
    // uXRCE-DDS expects ROS clock timestamps; never stamp old poses as fresh.
    out.timestamp = static_cast<uint64_t>(now_ns / 1000);
    out.timestamp_sample = static_cast<uint64_t>(sample_ns / 1000);
    // Both modes use the SAME position and attitude transform. Only the PX4
    // frame declaration changes, and only local_ned tells EKF2 that the
    // GNSS-denied LIO navigation axes are a fixed local NED convention.
    // PX4 ev_yaw_control.cpp sets yaw_align=true on POSE_FRAME_NED;
    // POSE_FRAME_FRD intentionally leaves yaw_align=false, blocking arming.
    out.pose_frame = pose_frame_mode_ == "local_ned"
                         ? px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED
                         : px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD;
    out.position = {float(ned.x()), float(ned.y()), float(ned.z())};
    out.q = {float(frd.w()), float(frd.x()), float(frd.y()), float(frd.z())};
    // LIO backend does not guarantee world-frame twist/covariance: do not invent EV velocity.
    out.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_UNKNOWN;
    out.velocity = {nan, nan, nan};
    out.angular_velocity = {nan, nan, nan};
    out.position_variance = {float(sigma_pos_*sigma_pos_),
                             float(sigma_pos_*sigma_pos_),
                             float(sigma_pos_*sigma_pos_)};
    out.orientation_variance = {float(sigma_roll_pitch_*sigma_roll_pitch_),
                                float(sigma_roll_pitch_*sigma_roll_pitch_),
                                float(sigma_yaw_*sigma_yaw_)};
    out.velocity_variance = {nan, nan, nan};
    out.reset_counter = 0; // A reset latches FAULT instead of silently rebasing EKF2.
    out.quality = 100;
    output_->publish(out);
    ++published_;
    last_published_ns_ = now_ns;
    if (!safety_fault_latched_)
      reason_ = source_hz_ < 15.0 ? "PUBLISHING_LIO_LOW_RATE" : "PUBLISHING_LIO";
  }

  void report() {
    const auto now_ns = now().nanoseconds();
    if (lio_healthy_ && armed_ && last_seen_ns_ > 0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now()-vehicle_status_receipt_).count() < 1.0 &&
        now_ns - last_seen_ns_ > static_cast<int64_t>(max_armed_ev_gap_s_*1e9)) {
      if (!safety_fault_latched_) {
        safety_fault_latched_ = true;
        RCLCPP_ERROR(get_logger(), "EV_INPUT_GAP_IN_FLIGHT: LIO stream timed out; mission gate closed");
      }
    }
    if (lio_healthy_ && last_seen_ns_ > 0 &&
        now_ns - last_seen_ns_ > static_cast<int64_t>(max_age_s_*1e9)) {
      // Lost pose: the EKF will not be given republished stale measurements.
      stable_ = 0;
      reason_ = "LIO_INPUT_STALE";
    }
    std::ostringstream out;
    out << "state=" << (safety_fault_latched_ ? "EKF_RESET_OR_EV_GAP_IN_FLIGHT" : reason_)
        << " tracking=" << (lio_healthy_ ? 1 : 0)
        << " fault_latched=" << (fault_latched_ || safety_fault_latched_ ? 1 : 0)
        << " safety_fault_latched=" << (safety_fault_latched_ ? 1 : 0)
        << " stable_samples=" << stable_ << " published=" << published_
        << " lio_hz=" << source_hz_
        << " last_sample_age_s=" << (last_seen_ns_ ? double(now_ns-last_seen_ns_)*1e-9 : -1.0)
        << " external_topic=" << output_topic_
        << " pose_frame_mode=" << pose_frame_mode_
        << " gravity_align_mode=" << gravity_align_mode_
        << " gravity_locked=" << (gravity_alignment_locked_ ? 1 : 0)
        << " gravity_samples=" << gravity_samples_
        << " gravity_leveling_deg=" << gravity_leveling_rad_ * 180.0 / 3.14159265358979323846;
    std_msgs::msg::String msg;
    msg.data = out.str();
    status_->publish(msg);
  }

  std::string input_topic_, output_topic_, source_world_, source_body_, reason_, pose_frame_mode_;
  std::string gravity_align_mode_, gravity_imu_topic_;
  int gravity_min_samples_ = 200, gravity_samples_ = 0;
  int64_t gravity_start_stamp_ns_ = 0, last_gravity_imu_stamp_ns_ = 0;
  double gravity_min_duration_s_ = 1.5, gravity_max_tilt_rad_ = 0.35;
  double gravity_sq_norm_sum_ = 0, gravity_leveling_rad_ = 0;
  bool gravity_samples_ready_ = false, gravity_alignment_locked_ = false;
  Eigen::Vector3d gravity_sum_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d static_specific_force_imu_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d world_level_rotation_ = Eigen::Matrix3d::Identity();
  double sigma_pos_{}, sigma_roll_pitch_{}, sigma_yaw_{}, max_age_s_{};
  double max_speed_{}, max_angle_rate_{}, source_hz_{};
  double max_armed_xy_reset_m_ = 0.5, max_armed_z_reset_m_ = 0.4;
  double max_armed_ev_gap_s_ = 0.35;
  int stable_samples_{}, stable_{};
  bool lio_healthy_ = false, fault_latched_ = false, have_last_pose_ = false;
  bool armed_ = false, safety_fault_latched_ = false, have_ekf_counters_ = false;
  uint8_t last_xy_reset_ = 0, last_z_reset_ = 0;
  std::chrono::steady_clock::time_point vehicle_status_receipt_{};
  int64_t last_seen_ns_ = 0, last_published_ns_ = 0;
  uint64_t published_ = 0;
  Eigen::Isometry3d base_to_imu_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d last_base_ = Eigen::Isometry3d::Identity();
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr output_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tracking_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<LioPx4EvBridge>()); }
  catch (const std::exception &error) {
    std::cerr << "LIO EV bridge: " << error.what() << std::endl;
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown();
  return 0;
}
