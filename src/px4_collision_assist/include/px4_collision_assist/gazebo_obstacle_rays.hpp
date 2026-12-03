#pragma once
#include <gazebo/msgs/laserscan_stamped.pb.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cmath>
#include <stdexcept>

namespace px4_collision_assist::manual_obstacle {
// Explicit schema: sensor-frame ray endpoint XYZ, ray_return=1 finite hit,
// 2 certified positive-infinity/max-range return, 0 invalid. Never consumed
// by FAST-LIO or substituted for its original unorganised hit cloud.
inline sensor_msgs::msg::PointCloud2 rayCloud(const gazebo::msgs::LaserScanStamped &input,
                                             const std::string &frame) {
  const auto &s=input.scan();
  const uint64_t count=uint64_t(s.count())*s.vertical_count();
  if (input.time().sec()<0 || input.time().sec()>INT32_MAX || input.time().nsec()<0 || input.time().nsec()>=1000000000 ||
      s.count()<2 || !s.vertical_count() || count>1000000 || count!=uint64_t(s.ranges_size()) ||
      !std::isfinite(s.range_min()) || !std::isfinite(s.range_max()) || s.range_min()<=0 || s.range_max()<=s.range_min() ||
      !std::isfinite(s.angle_min()) || !std::isfinite(s.angle_max()) || !std::isfinite(s.angle_step()) || s.angle_step()<=0 ||
      s.angle_step()>1.1*M_PI/180 ||
      std::abs(s.angle_min()+(s.count()-1)*s.angle_step()-s.angle_max())>1e-4 ||
      !std::isfinite(s.vertical_angle_min()) || !std::isfinite(s.vertical_angle_step()) ||
      s.vertical_angle_step()<0 || !std::isfinite(s.vertical_angle_max()) ||
      std::abs(s.vertical_angle_min()+(s.vertical_count()-1)*s.vertical_angle_step()-s.vertical_angle_max())>1e-4)
    throw std::invalid_argument("Invalid or undersampled Gazebo ray scan");
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id=frame;
  cloud.header.stamp.sec=input.time().sec();cloud.header.stamp.nanosec=input.time().nsec();
  cloud.height=1;cloud.width=count;cloud.is_dense=false;
  const uint16_t endian=1;cloud.is_bigendian=*reinterpret_cast<const uint8_t *>(&endian)!=1;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(5,"x",1,sensor_msgs::msg::PointField::FLOAT32,
    "y",1,sensor_msgs::msg::PointField::FLOAT32,"z",1,sensor_msgs::msg::PointField::FLOAT32,
    "ray_return",1,sensor_msgs::msg::PointField::UINT8,"_padding",3,sensor_msgs::msg::PointField::UINT8);
  modifier.resize(count);
  sensor_msgs::PointCloud2Iterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z");
  sensor_msgs::PointCloud2Iterator<uint8_t> kind(cloud,"ray_return");
  for(uint32_t v=0;v<s.vertical_count();++v) for(uint32_t h=0;h<s.count();++h) {
    double range=s.ranges(v*s.count()+h);
    const bool clear=std::isinf(range) && range>0;
    *kind=clear ? 2 : (std::isfinite(range) && range>=s.range_min() && range<=s.range_max() ? 1 : 0);
    if(clear) range=s.range_max();
    if(!*kind) range=NAN;
    const double az=s.angle_min()+h*s.angle_step(),el=s.vertical_angle_min()+v*s.vertical_angle_step();
    *x=range*std::cos(el)*std::cos(az);*y=range*std::cos(el)*std::sin(az);*z=range*std::sin(el);
    ++x;++y;++z;++kind;
  }
  return cloud;
}
}  // namespace px4_collision_assist::manual_obstacle
