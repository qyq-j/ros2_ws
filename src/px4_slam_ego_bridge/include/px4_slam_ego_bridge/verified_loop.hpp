#pragma once
#include <px4_slam_ego_bridge/keyframe_graph.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
namespace px4_slam_ego_bridge {
using MappingCloud=pcl::PointCloud<pcl::PointXYZ>;
struct LoopMatch {bool accepted=false;Pose3 relative=Pose3::Identity();double fitness=0,overlap=0,geometry_ratio=0;};
LoopMatch verifyLoop(const MappingCloud::ConstPtr &source,const MappingCloud::ConstPtr &target,const Pose3 &initial);
}
