#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <Eigen/Geometry>
#include <limits>
namespace btc_adapter {
using Cloud=pcl::PointCloud<pcl::PointXYZI>;
using TargetTree=pcl::search::KdTree<pcl::PointXYZI>;
struct Refinement {
  Eigen::Matrix4f pose=Eigen::Matrix4f::Identity();
  Cloud::Ptr aligned=std::make_shared<Cloud>();
  double mse=std::numeric_limits<double>::infinity(),overlap=0;
  bool converged=false,passed=false;
};
Refinement refine(Cloud::ConstPtr source,Cloud::ConstPtr target,
                  const Eigen::Matrix4f& guess,double max_mse,double min_overlap,
                  TargetTree::Ptr tree=nullptr);
Refinement refineGravity(Cloud::ConstPtr source,Cloud::ConstPtr target,
                  const Eigen::Matrix4f& guess,const Eigen::Matrix3d& local_from_sensor,
                  double max_mse,double min_overlap,TargetTree::Ptr tree=nullptr,
                  double correspondence=.75,int iterations=40);
}
