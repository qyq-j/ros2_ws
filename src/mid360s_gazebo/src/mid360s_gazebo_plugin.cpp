// Mid-360S ROS2/Gazebo Classic approximation with driver-compatible messages.
// Optical scan law and reflectivity are approximate, not reverse-engineered
// Livox firmware. Each ray batch uses its ACTUAL Gazebo simulation timestamp.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "mid360s_scan_pattern.hpp"

#include <boost/pointer_cast.hpp>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo_ros/node.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <livox_ros_driver2/msg/custom_point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace gazebo {

class Mid360SGazeboPlugin final : public ModelPlugin {
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    if (!model || !sdf) throw std::runtime_error("Mid360S: model/SDF missing");
    model_ = std::move(model);
    world_ = model_->GetWorld();
    const auto linkName = Param<std::string>(sdf, "link_name", "mid360s");
    link_ = model_->GetLink(linkName);
    if (!link_) throw std::runtime_error("Mid360S: missing link " + linkName);

    frameId_ = Param<std::string>(sdf, "frame_id", "mid360s");
    topic_ = Param<std::string>(sdf, "lidar_topic", "/livox/lidar");
    rayTopic_ = Param<std::string>(sdf, "obstacle_ray_topic", "/mid360s/obstacle_ray_cloud");
    const int format = Param<int>(sdf, "xfer_format", 1);
    pointRate_ = Param<int>(sdf, "point_rate", 200000);
    sliceRate_ = Param<int>(sdf, "slice_rate_hz", 200);
    frameRate_ = Param<int>(sdf, "frame_rate_hz", 10);
    rangeMin_ = Param<double>(sdf, "range_min", .1);
    rangeMax_ = Param<double>(sdf, "range_max", 100.);
    rangeSigma_ = Param<double>(sdf, "range_noise_sigma_m", .012);
    lidarId_ = Param<int>(sdf, "lidar_id", 0);
    if ((format != 0 && format != 1) || frameId_.empty() || topic_.empty() || rayTopic_.empty() || rayTopic_ == topic_
        || pointRate_ < 1000 || pointRate_ > 200000 || sliceRate_ < 10
        || sliceRate_ > 500 || frameRate_ < 1 || frameRate_ > 100
        || sliceRate_ < frameRate_ || pointRate_ / sliceRate_ > 5000
        || rangeMin_ < .1 || rangeMax_ > 100. || rangeMax_ <= rangeMin_
        || rangeSigma_ < 0. || rangeSigma_ > .1 || lidarId_ < 0 || lidarId_ > 255)
      throw std::invalid_argument("Mid360S: invalid rate/format/range parameters");
    xferFormat_ = format;

    const auto physicsEngine = world_->Physics();
    if (!physicsEngine) throw std::runtime_error("Mid360S: no Gazebo physics");
    ray_ = boost::dynamic_pointer_cast<physics::RayShape>(
      physicsEngine->CreateShape("ray", physics::CollisionPtr()));
    if (!ray_) throw std::runtime_error("Mid360S: physics RayShape unavailable");

    rosNode_ = gazebo_ros::Node::Get(sdf);
    if (!rosNode_) throw std::runtime_error("Mid360S: gazebo_ros node unavailable");
    auto qos = rclcpp::SensorDataQoS().keep_last(5);
    if (xferFormat_ == 1)
      customPub_ = rosNode_->create_publisher<livox_ros_driver2::msg::CustomMsg>(topic_, qos);
    else
      cloudPub_ = rosNode_->create_publisher<sensor_msgs::msg::PointCloud2>(topic_, qos);
    // Side channel: real Gazebo ray results only. Never feed into FAST-LIO.
    rayCloudPub_ = rosNode_->create_publisher<sensor_msgs::msg::PointCloud2>(rayTopic_, qos);

    slicePeriodNs_ = static_cast<uint64_t>(std::llround(1e9 / sliceRate_));
    framePeriodNs_ = static_cast<uint64_t>(std::llround(1e9 / frameRate_));
    raysPerSlice_ = static_cast<unsigned int>(std::lround(
      static_cast<double>(pointRate_) / sliceRate_));
    raysPerFrame_ = static_cast<unsigned int>(std::lround(
      static_cast<double>(pointRate_) / frameRate_));
    connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&Mid360SGazeboPlugin::OnUpdate, this, std::placeholders::_1));
    RCLCPP_INFO(rosNode_->get_logger(),
      "Mid360S sim: topic=%s type=%s pointRate=%d slices=%dHz frames=%dHz FOV=360x[-7,52]deg "
      "(simple per-frame 360x59 ray raster; actual Gazebo slice timestamps; Livox message compatible)",
      topic_.c_str(), xferFormat_ == 1 ? "livox_ros_driver2/CustomMsg" : "PointCloud2",
      pointRate_, sliceRate_, frameRate_);
  }

private:
  template<class T>
  T Param(const sdf::ElementPtr &sdf, const std::string &key, const T &fallback) {
    return sdf->HasElement(key) ? sdf->Get<T>(key) : fallback;
  }

  static uint64_t Ns(const common::Time &t) {
    return static_cast<uint64_t>(t.sec) * 1000000000ULL + static_cast<uint64_t>(t.nsec);
  }

  void OnUpdate(const common::UpdateInfo &info) {
    const uint64_t simNs = Ns(info.simTime);
    // Never synthesize missed rays after the simulator lags: that would
    // incorrectly claim old poses / per-point acquisition timestamps.
    if (!started_ || simNs < lastSimNs_) {
      framePoints_.clear();
      frameRays_.clear();
      frameRayIndex_ = 0;
      rayFirstStampNs_ = 0;
      frameStartNs_ = simNs;
      nextSliceNs_ = simNs;
      started_ = true;
    }
    lastSimNs_ = simNs;
    if (simNs >= frameStartNs_ + framePeriodNs_) {
      PublishFrame();
      framePoints_.clear();
      frameRays_.clear();
      frameRayIndex_ = 0;
      rayFirstStampNs_ = 0;
      frameStartNs_ = simNs;
    }
    if (simNs < nextSliceNs_) return;
    nextSliceNs_ = simNs + slicePeriodNs_;
    FireSlice(simNs);
  }

  void FireSlice(uint64_t stampNs) {
    if (rayFirstStampNs_ == 0) rayFirstStampNs_ = stampNs;
    const auto pose = link_->WorldPose();
    const auto origin = pose.Pos();
    std::normal_distribution<double> rangeNoise(0., rangeSigma_);
    // Plain full-envelope ray raster. Each direction is queried against
    // Gazebo physics at THIS slice's real simulation pose/time.
    // Do not manufacture unsampled per-ray timestamps.
    for (unsigned int i = 0; i < raysPerSlice_; ++i) {
      const uint32_t rayIndex = frameRayIndex_++;
      const auto angles = mid360s_gazebo::ScanAnglesForRay(
          rayIndex, raysPerFrame_);
      const double azimuth = angles.azimuth_rad;
      const double el = angles.elevation_rad;
      const double ce = std::cos(el);
      const ignition::math::Vector3d localDirection(
        ce * std::cos(azimuth), ce * std::sin(azimuth), std::sin(el));
      const ignition::math::Vector3d direction =
        pose.Rot().RotateVector(localDirection);
      ray_->SetPoints(origin + direction * rangeMin_,
                      origin + direction * rangeMax_);
      double measured = rangeMax_;
      std::string hitEntity;
      ray_->GetIntersection(measured, hitEntity);
      // Keep the original hit/non-hit threshold for FAST-LIO bit-for-bit.
      const bool validRange = std::isfinite(measured) && measured >= 0.;
      const bool hit = validRange && measured < rangeMax_ - rangeMin_;
      // A no-return is certified ONLY when Gazebo reports no collision entity
      // and the ray traversed the full queried interval. Ambiguous errors
      // remain unknown, never free space.
      const bool noReturn = validRange && !hit && hitEntity.empty();
      if (hit || noReturn) {
        const double evidenceRange = hit ? rangeMin_ + measured : rangeMax_;
        const auto ep = localDirection * evidenceRange;
        frameRays_.push_back({static_cast<float>(ep.X()),
                              static_cast<float>(ep.Y()),
                              static_cast<float>(ep.Z()),
                              static_cast<uint8_t>(hit ? 1 : 2)});
      }
      if (!hit) continue;  // FAST-LIO must ONLY consume physical returns.
      const double range = std::clamp(rangeMin_ + measured + rangeNoise(random_),
                                      rangeMin_, rangeMax_);
      // Return the hit in the SENSOR local frame, not world / aircraft frame.
      livox_ros_driver2::msg::CustomPoint point;
      point.offset_time = static_cast<uint32_t>(stampNs - frameStartNs_);
      point.x = static_cast<float>(range * localDirection.X());
      point.y = static_cast<float>(range * localDirection.Y());
      point.z = static_cast<float>(range * localDirection.Z());
      point.reflectivity = 100; // placeholder, NOT material reflectance
      point.tag = 0x00; // valid first return; not simulated signal diagnostics
      point.line = static_cast<uint8_t>(rayIndex % 4);
      framePoints_.push_back(point);
    }
  }

  // Explicit sensor-frame ray endpoints: 1=hit, 2=certified no-return.
  // Sampled directions come from FireSlice's actual Gazebo RayShape queries.
  // This is NOT a synthetic 360-degree clear scan. Unobserved sectors remain
  // unknown at the downstream PX4 Collision Prevention bridge.
  void PublishObstacleRayCloud() {
    if (!rayCloudPub_ || frameRays_.empty() || rayFirstStampNs_ == 0) return;
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp.sec = static_cast<int32_t>(rayFirstStampNs_ / 1000000000ULL);
    msg.header.stamp.nanosec = static_cast<uint32_t>(rayFirstStampNs_ % 1000000000ULL);
    msg.header.frame_id = frameId_;
    msg.height = 1;
    msg.width = static_cast<uint32_t>(frameRays_.size());
    msg.is_bigendian = false;
    msg.is_dense = true;
    msg.fields.resize(4);
    const std::string names[] = {"x", "y", "z", "ray_return"};
    const uint32_t offsets[] = {0, 4, 8, 12};
    for (std::size_t i = 0; i < 4; ++i) {
      msg.fields[i].name = names[i];
      msg.fields[i].offset = offsets[i];
      msg.fields[i].count = 1;
      msg.fields[i].datatype = i < 3
          ? sensor_msgs::msg::PointField::FLOAT32
          : sensor_msgs::msg::PointField::UINT8;
    }
    msg.point_step = 16;  // aligned XYZ + one uint8 + three padding bytes
    msg.row_step = msg.width * msg.point_step;
    msg.data.assign(msg.row_step, 0);
    for (std::size_t i = 0; i < frameRays_.size(); ++i) {
      const auto &p = frameRays_[i];
      uint8_t *dest = msg.data.data() + i * msg.point_step;
      std::memcpy(dest + 0, &p.x, 4);
      std::memcpy(dest + 4, &p.y, 4);
      std::memcpy(dest + 8, &p.z, 4);
      dest[12] = p.kind;
    }
    rayCloudPub_->publish(msg);
  }

  void PublishFrame() {
    PublishObstacleRayCloud();
    if (framePoints_.empty()) return;
    // The Livox timebase represents the first VALID point, which may occur
    // after the beginning of the nominal frame if early rays had no return.
    const uint32_t initialOffsetNs = framePoints_.front().offset_time;
    const uint64_t firstPointNs = frameStartNs_ + initialOffsetNs;
    for (auto &point : framePoints_) point.offset_time -= initialOffsetNs;
    // No simultaneous second publisher of a different type at this name.
    if (xferFormat_ == 1) {
      livox_ros_driver2::msg::CustomMsg msg;
      // ROS2 Humble: builtin_interfaces/Time uses int32 sec + uint32 nanosec;
      // rclcpp::Time has no to_msg() member in this distribution.
      msg.header.stamp.sec = static_cast<int32_t>(firstPointNs / 1000000000ULL);
      msg.header.stamp.nanosec = static_cast<uint32_t>(firstPointNs % 1000000000ULL);
      msg.header.frame_id = frameId_;
      msg.timebase = firstPointNs; // first valid point, nanoseconds
      msg.point_num = static_cast<uint32_t>(framePoints_.size());
      msg.lidar_id = static_cast<uint8_t>(lidarId_);
      msg.rsvd = {0, 0, 0};
      msg.points.swap(framePoints_);
      customPub_->publish(msg);
    } else {
      sensor_msgs::msg::PointCloud2 msg;
      // ROS2 Humble: builtin_interfaces/Time uses int32 sec + uint32 nanosec;
      // rclcpp::Time has no to_msg() member in this distribution.
      msg.header.stamp.sec = static_cast<int32_t>(firstPointNs / 1000000000ULL);
      msg.header.stamp.nanosec = static_cast<uint32_t>(firstPointNs % 1000000000ULL);
      msg.header.frame_id = frameId_;
      msg.height = 1;
      msg.width = static_cast<uint32_t>(framePoints_.size());
      msg.is_bigendian = false;
      msg.is_dense = true;
      // Official Livox ROS driver2 schema:
      // x,y,z,intensity float32; tag,line uint8; timestamp float64.
      // The point timestamp stores OFFSET NANOSECONDS from header/timebase.
      msg.fields.resize(7);
      const std::string names[] = {"x","y","z","intensity","tag","line","timestamp"};
      const uint32_t offsets[] = {0,4,8,12,16,17,18};
      for (unsigned int i = 0; i < 7; ++i) {
        msg.fields[i].name = names[i];
        msg.fields[i].offset = offsets[i];
        msg.fields[i].count = 1;
        msg.fields[i].datatype = i < 4
          ? sensor_msgs::msg::PointField::FLOAT32
          : (i < 6 ? sensor_msgs::msg::PointField::UINT8
                   : sensor_msgs::msg::PointField::FLOAT64);
      }
      msg.point_step = 26;
      msg.row_step = msg.point_step * msg.width;
      msg.data.assign(msg.row_step, 0);
      for (std::size_t i = 0; i < framePoints_.size(); ++i) {
        const auto &p = framePoints_[i];
        uint8_t *dest = msg.data.data() + i * msg.point_step;
        const float intensity = static_cast<float>(p.reflectivity);
        const double timeNs = static_cast<double>(p.offset_time);
        std::memcpy(dest + 0, &p.x, 4);
        std::memcpy(dest + 4, &p.y, 4);
        std::memcpy(dest + 8, &p.z, 4);
        std::memcpy(dest + 12, &intensity, 4);
        dest[16] = p.tag;
        dest[17] = p.line;
        std::memcpy(dest + 18, &timeNs, 8);
      }
      cloudPub_->publish(msg);
    }
  }

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::LinkPtr link_;
  physics::RayShapePtr ray_;
  event::ConnectionPtr connection_;
  gazebo_ros::Node::SharedPtr rosNode_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr customPub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloudPub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr rayCloudPub_;
  std::string frameId_, topic_, rayTopic_;
  int xferFormat_ = 1, pointRate_ = 200000, sliceRate_ = 200, frameRate_ = 10;
  int lidarId_ = 0;
  double rangeMin_ = .1, rangeMax_ = 100., rangeSigma_ = .012;
  uint64_t slicePeriodNs_ = 5000000, framePeriodNs_ = 100000000;
  uint64_t frameStartNs_ = 0, nextSliceNs_ = 0, lastSimNs_ = 0;
  uint64_t rayFirstStampNs_ = 0;
  uint32_t frameRayIndex_ = 0;
  bool started_ = false;
  unsigned int raysPerSlice_ = 2000, raysPerFrame_ = 20000;
  std::mt19937 random_{20261111};
  std::vector<livox_ros_driver2::msg::CustomPoint> framePoints_;
  struct RayEvidence { float x, y, z; uint8_t kind; };
  std::vector<RayEvidence> frameRays_;
};

GZ_REGISTER_MODEL_PLUGIN(Mid360SGazeboPlugin)

} // namespace gazebo
