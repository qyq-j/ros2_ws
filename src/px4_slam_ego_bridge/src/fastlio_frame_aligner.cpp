#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <stdexcept>
#include <vector>
#include <deque>
#include <limits>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

class FastlioFrameAligner : public rclcpp::Node
{
#ifdef FASTLIO_ALIGNMENT_REGRESSION
  friend class FrameAlignmentRegression;
#endif
public:
  FastlioFrameAligner() : Node("fastlio_frame_aligner")
  {
    ego_odom_topic_ = declare_parameter<std::string>("ego_odom_topic", "/ego/odom");
    fastlio_odom_topic_ = declare_parameter<std::string>("fastlio_odom_topic", "/Odometry");
    ego_frame_ = declare_parameter<std::string>("ego_frame", "ego_map");
    fastlio_frame_override_ = declare_parameter<std::string>("fastlio_frame", "");
    sync_tolerance_sec_ = declare_parameter<double>("sync_tolerance_sec", 0.10);
    use_reference_alignment_=declare_parameter<bool>("use_reference_alignment",false);
    const auto samples_required_param =
      declare_parameter<int64_t>("samples_required", 20);
    samples_required_ = static_cast<int>(
      std::max<int64_t>(1, samples_required_param));

    const double bx = declare_parameter<double>("base_to_fastlio_body_x", 0.0);
    const double by = declare_parameter<double>("base_to_fastlio_body_y", 0.0);
    const double bz = declare_parameter<double>("base_to_fastlio_body_z", 0.0);
    const double br = declare_parameter<double>("base_to_fastlio_body_roll", 0.0);
    const double bp = declare_parameter<double>("base_to_fastlio_body_pitch", 0.0);
    const double byaw = declare_parameter<double>("base_to_fastlio_body_yaw", 0.0);

    tf2::Quaternion q_base_fast;
    q_base_fast.setRPY(br, bp, byaw);
    q_base_fast.normalize();
    T_base_fast_body_.setOrigin(tf2::Vector3(bx, by, bz));
    T_base_fast_body_.setRotation(q_base_fast);

    auto qos = rclcpp::SensorDataQoS();
    ego_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      ego_odom_topic_, qos,
      std::bind(&FastlioFrameAligner::egoCallback, this, std::placeholders::_1));
    fast_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      fastlio_odom_topic_, qos,
      std::bind(&FastlioFrameAligner::fastCallback, this, std::placeholders::_1));
    alignment_sub_=create_subscription<geometry_msgs::msg::TransformStamped>(
      "/fastlio/reference_alignment",rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&FastlioFrameAligner::alignmentCallback,this,std::placeholders::_1));

    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/ego/fastlio_alignment_status", rclcpp::QoS(1).transient_local().reliable());
    static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    publishStatus("WAIT_ODOM");
    RCLCPP_WARN(get_logger(),
      "FAST-LIO frame aligner: ego=%s, fastlio=%s. Assumes both odometries describe the same physical body; configure base_to_fastlio_body_* if FAST-LIO child frame is an IMU/LiDAR frame.",
      ego_odom_topic_.c_str(), fastlio_odom_topic_.c_str());
  }

private:
  void alignmentCallback(const geometry_msgs::msg::TransformStamped::SharedPtr msg)
  {
    if(!use_reference_alignment_||!msg||motion_alignment_applied_)return;
    const auto &p=msg->transform.translation;const auto &q=msg->transform.rotation;
    const double norm=q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
    const std::string expected=fastlio_frame_override_.empty()?fastlio_frame_resolved_:fastlio_frame_override_;
    if(msg->header.frame_id!=ego_frame_ || msg->child_frame_id.empty() ||
       msg->child_frame_id==ego_frame_ || (!expected.empty()&&msg->child_frame_id!=expected) ||
       stampSec(msg->header.stamp)<=0 || !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
       !std::isfinite(norm)||std::fabs(norm-1.0)>0.001) {
      RCLCPP_ERROR(get_logger(),"Rejected invalid authoritative FAST-LIO map alignment");return;
    }
    latest_transform_=*msg;
    static_broadcaster_->sendTransform(latest_transform_);
    fastlio_frame_resolved_=msg->child_frame_id;
    locked_=true;motion_alignment_applied_=true;
    publishStatus("LOCKED_REFERENCE "+ego_frame_+"->"+fastlio_frame_resolved_);
    RCLCPP_WARN(get_logger(),"Applied fixed FAST-LIO reference alignment: %s -> %s; shared with mapping guard and fusion",
      ego_frame_.c_str(),fastlio_frame_resolved_.c_str());
  }

  static tf2::Transform poseToTf(const geometry_msgs::msg::Pose & pose)
  {
    tf2::Quaternion q;
    tf2::fromMsg(pose.orientation, q);
    if (q.length2() < 1e-12) q.setValue(0, 0, 0, 1);
    q.normalize();
    return tf2::Transform(q, tf2::Vector3(
      pose.position.x, pose.position.y, pose.position.z));
  }

  static double stampSec(const builtin_interfaces::msg::Time & stamp)
  {
    return static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
  }

  void egoCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (!msg || locked_) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_ego_ = msg;
      ego_history_.push_back(msg);
      while(ego_history_.size()>600)ego_history_.pop_front();
    }
    tryAlign();
  }

  void fastCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (!msg || locked_) return;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_fast_ = msg;
    }
    tryAlign();
  }

  void tryAlign()
  {
    nav_msgs::msg::Odometry::SharedPtr ego;
    nav_msgs::msg::Odometry::SharedPtr fast;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_ego_ || !latest_fast_ || locked_) return;
      ego = latest_ego_;
      fast = latest_fast_;
      double best=std::numeric_limits<double>::infinity();
      for(const auto &candidate:ego_history_) {
        const double dt=std::fabs(stampSec(candidate->header.stamp)-stampSec(fast->header.stamp));
        if(dt<best) {best=dt;ego=candidate;}
      }
    }

    const double dt = std::fabs(stampSec(ego->header.stamp) - stampSec(fast->header.stamp));
    if (dt > sync_tolerance_sec_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "Waiting synchronized odometry: dt=%.3fs > %.3fs", dt, sync_tolerance_sec_);
      return;
    }
    // Each LiDAR frame is one sample. Repeated high-rate PX4 callbacks must not
    // turn one stale LiDAR pose into twenty apparent calibration observations.
    const double fast_stamp=stampSec(fast->header.stamp);
    if(fast_stamp<=last_sample_stamp_)return;

    const std::string fast_frame = fastlio_frame_override_.empty()
      ? fast->header.frame_id : fastlio_frame_override_;
    if (fast_frame.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "FAST-LIO odometry header.frame_id is empty; set parameter fastlio_frame");
      return;
    }

    // T_E_B: base_link in ego_map.
    // T_F_Bf: FAST-LIO child/body frame in FAST-LIO map frame.
    // T_B_Bf: FAST-LIO body frame in base_link (mounting extrinsic).
    // Therefore: T_E_F = T_E_B * T_B_Bf * inverse(T_F_Bf).
    const tf2::Transform T_E_B = poseToTf(ego->pose.pose);
    const tf2::Transform T_F_Bf = poseToTf(fast->pose.pose);
    const tf2::Transform T_E_F = T_E_B * T_base_fast_body_ * T_F_Bf.inverse();

    samples_.push_back(T_E_F);
    last_sample_stamp_=fast_stamp;
    fastlio_frame_resolved_ = fast_frame;
    if (static_cast<int>(samples_.size()) < samples_required_) {
      publishStatus("COLLECTING " + std::to_string(samples_.size()) + "/" + std::to_string(samples_required_));
      return;
    }

    tf2::Vector3 t_sum(0, 0, 0);
    tf2::Quaternion q_ref = samples_.front().getRotation();
    q_ref.normalize();
    double qx = 0, qy = 0, qz = 0, qw = 0;
    for (const auto & tf : samples_) {
      t_sum += tf.getOrigin();
      tf2::Quaternion q = tf.getRotation();
      q.normalize();
      if (q.dot(q_ref) < 0.0) q = tf2::Quaternion(-q.x(), -q.y(), -q.z(), -q.w());
      qx += q.x(); qy += q.y(); qz += q.z(); qw += q.w();
    }
    const double n = static_cast<double>(samples_.size());
    tf2::Vector3 t = t_sum / n;
    tf2::Quaternion q(qx / n, qy / n, qz / n, qw / n);
    q.normalize();

    geometry_msgs::msg::TransformStamped out;
    out.header.stamp = now();
    out.header.frame_id = ego_frame_;
    out.child_frame_id = fastlio_frame_resolved_;
    out.transform.translation.x = t.x();
    out.transform.translation.y = t.y();
    out.transform.translation.z = t.z();
    out.transform.rotation = tf2::toMsg(q);
    latest_transform_=out;
    static_broadcaster_->sendTransform(out);
    locked_ = true;

    publishStatus(std::string(use_reference_alignment_ ? "PROVISIONAL_ATTITUDE " : "LOCKED ") + ego_frame_ + "->" + fastlio_frame_resolved_);
    RCLCPP_WARN(get_logger(),
      "FAST-LIO initial alignment %s: %s -> %s | t=(%.3f %.3f %.3f), samples=%zu",
      use_reference_alignment_ ? "PROVISIONAL" : "LOCKED",
      ego_frame_.c_str(), fastlio_frame_resolved_.c_str(), t.x(), t.y(), t.z(), samples_.size());
  }

  void publishStatus(const std::string & s)
  {
    std_msgs::msg::String msg;
    msg.data = s;
    status_pub_->publish(msg);
  }

  std::string ego_odom_topic_;
  std::string fastlio_odom_topic_;
  std::string ego_frame_;
  std::string fastlio_frame_override_;
  std::string fastlio_frame_resolved_;
  double sync_tolerance_sec_{0.10};
  int samples_required_{20};
  bool locked_{false};
  bool use_reference_alignment_{false},motion_alignment_applied_{false};
  geometry_msgs::msg::TransformStamped latest_transform_;
  double last_sample_stamp_{-1.0};

  tf2::Transform T_base_fast_body_{tf2::Transform::getIdentity()};
  std::mutex mutex_;
  nav_msgs::msg::Odometry::SharedPtr latest_ego_;
  nav_msgs::msg::Odometry::SharedPtr latest_fast_;
  std::deque<nav_msgs::msg::Odometry::SharedPtr> ego_history_;
  std::vector<tf2::Transform> samples_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ego_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr fast_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr alignment_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FastlioFrameAligner>());
  rclcpp::shutdown();
  return 0;
}
