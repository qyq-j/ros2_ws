#pragma once
#include <Eigen/Geometry>
#include <vector>
#include <optional>

namespace px4_slam_ego_bridge {
using Pose3=Eigen::Isometry3d;
using Vector6=Eigen::Matrix<double,6,1>;
struct GraphFrame {
    Pose3 pose=Pose3::Identity(),native=Pose3::Identity();
    std::optional<Eigen::Vector3d> reference;
    Eigen::Vector3d variance=Eigen::Vector3d::Constant(.09);
    double stamp=0;
};
struct GraphEdge {
    size_t first=0,second=0;
    Pose3 relative=Pose3::Identity();
    Vector6 sigma=Vector6::Constant(.1);
    bool loop=false;
};
class KeyframeGraph {
public:
    size_t window=80;
    std::vector<GraphFrame> frames;
    std::vector<GraphEdge> edges;
    static Eigen::Vector3d rotationLog(const Eigen::Matrix3d &rotation);
    static Pose3 perturb(Pose3 pose,const Vector6 &delta);
    static Vector6 residual(const GraphEdge &edge,const std::vector<GraphFrame> &frames);
    double cost() const;
    bool optimize(int iterations=5);
};
} // namespace px4_slam_ego_bridge
