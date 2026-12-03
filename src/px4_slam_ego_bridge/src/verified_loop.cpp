#include <px4_slam_ego_bridge/verified_loop.hpp>
#include <pcl/registration/icp.h>
#include <pcl/features/normal_3d.h>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/Eigenvalues>
namespace px4_slam_ego_bridge {
LoopMatch verifyLoop(const MappingCloud::ConstPtr &source,const MappingCloud::ConstPtr &target,const Pose3 &initial) {
    LoopMatch result;if(source->size()<300||target->size()<300||!initial.matrix().allFinite())return result;
    pcl::IterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> icp;
    icp.setInputSource(source);icp.setInputTarget(target);icp.setMaximumIterations(30);
    icp.setMaxCorrespondenceDistance(.8);icp.setTransformationEpsilon(1e-7);icp.setEuclideanFitnessEpsilon(1e-6);
    MappingCloud transformed;icp.align(transformed,initial.matrix().cast<float>());
    if(!icp.hasConverged())return result;
    result.relative.matrix()=icp.getFinalTransformation().cast<double>();result.fitness=icp.getFitnessScore(.5);
    const Pose3 correction=initial.inverse()*result.relative;
    if(!std::isfinite(result.fitness)||result.fitness>.025||correction.translation().norm()>1.0||
       KeyframeGraph::rotationLog(correction.linear()).norm()>.2)return result;
    // A long wall/floor can register with a tiny residual while leaving travel
    // direction unobservable. Verify all six geometric directions explicitly.
    auto normals=std::make_shared<pcl::PointCloud<pcl::Normal>>();
    pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> estimator;
    estimator.setInputCloud(target);estimator.setKSearch(15);estimator.compute(*normals);
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(target);
    Eigen::Matrix<double,6,6> information=Eigen::Matrix<double,6,6>::Zero();
    size_t matches=0;std::vector<int> ids(1);std::vector<float> distances(1);
    for(const auto &point:transformed)if(tree.nearestKSearch(point,1,ids,distances)&&distances[0]<.09f) {
        const auto &normal=normals->points[ids[0]];Eigen::Vector3d n(normal.normal_x,normal.normal_y,normal.normal_z);
        if(!n.allFinite()||n.norm()<.5)continue;
        const Eigen::Vector3d p(point.x,point.y,point.z);
        Vector6 jacobian;jacobian<<n,p.cross(n)/10.;information+=jacobian*jacobian.transpose();++matches;
    }
    result.overlap=static_cast<double>(matches)/source->size();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> eigen(information);
    if(eigen.info()!=Eigen::Success||eigen.eigenvalues().maxCoeff()<1)return result;
    result.geometry_ratio=eigen.eigenvalues().minCoeff()/eigen.eigenvalues().maxCoeff();
    result.accepted=result.overlap>=.65&&result.geometry_ratio>=.008;
    return result;
}
}
