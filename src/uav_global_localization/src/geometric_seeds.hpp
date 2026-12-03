#pragma once
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <array>
#include <vector>
namespace btc_adapter {
// Bounded global geometry search. Proposals are not accepted poses; callers
// must independently refine and validate against the immutable saved map.
class GeometricSeeds {
 public:
  using Planes=pcl::PointCloud<pcl::PointXYZINormal>;
  explicit GeometricSeeds(const Planes::ConstPtr &map);
  std::vector<Eigen::Matrix4d> propose(const Planes::ConstPtr &query,
      const Eigen::Matrix3d &local_from_sensor,size_t limit=12)const;
 private:
  Eigen::Vector3d origin_=Eigen::Vector3d::Zero();
  Eigen::Vector3i dims_=Eigen::Vector3i::Zero();
  std::vector<uint8_t> grid_;
  std::vector<double> horizontal_heights_;
  size_t index(int x,int y,int z,int direction)const;
};
}
