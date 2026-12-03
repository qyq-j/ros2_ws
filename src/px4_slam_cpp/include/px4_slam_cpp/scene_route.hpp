#pragma once
#include <px4_slam_cpp/inspection_scene.hpp>
#include <px4_slam_cpp/mission_order.hpp>
#include <pcl/kdtree/kdtree_flann.h>
#include <functional>

namespace inspection_scene {
struct RouteSearchStats {
    size_t expanded=0,discovered=0;
    double elapsed_s=0;
};
struct MissionRoutes {
    MissionVisitOrder visit;
    std::vector<std::vector<Eigen::Vector3d>> legs;
};
// Occupied-surface prior: unobserved volume inside the configured envelope is
// not certified free. Live perception and EGO collision checks remain mandatory.
class RoutePlanner {
public:
    RoutePlanner(Cloud::ConstPtr map,double resolution=.5,double clearance=.8,double height_margin=5.0);
    std::vector<Eigen::Vector3d> plan(const Eigen::Vector3d &start,const Eigen::Vector3d &goal,
                                    RouteSearchStats *statistics=nullptr) const;
    bool segmentFree(const Eigen::Vector3d &a,const Eigen::Vector3d &b) const;
    // Optimize a complete home -> all tasks -> home tour using actual checked
    // A* polyline lengths. Reversed cached edges keep symmetric costs/geometry.
    MissionRoutes planMission(const Eigen::Vector3d &home,const std::vector<Eigen::Vector3d> &points,
        size_t max_points=default_mission_order_max_points,
        const std::function<void(size_t,size_t,const RouteSearchStats &)> &progress={},double timeout_s=2.) const;
private:
    bool free(const Eigen::Vector3d &p) const;
    double distance(const Eigen::Vector3d &p) const;
    bool bounded(const Eigen::Vector3d &p) const;
    bool segmentFreeKnown(const Eigen::Vector3d &a,const Eigen::Vector3d &b,double da,double db) const;
    Cloud::ConstPtr map_;
    pcl::KdTreeFLANN<pcl::PointXYZ> tree_;
    Eigen::Vector3d low_,high_;
    double resolution_,clearance_;
};
}
