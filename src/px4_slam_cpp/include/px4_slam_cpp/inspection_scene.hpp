#pragma once
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <nlohmann/json.hpp>
#include <filesystem>
#include <string>
#include <vector>
#include <unordered_set>
#include <memory>
#include <cmath>
#include <cstdint>

namespace inspection_scene {
using Cloud=pcl::PointCloud<pcl::PointXYZ>;
using Pose=Eigen::Isometry3d;
using Json=nlohmann::json;

// Identifies voxels observed by archived sensor rays, including known free
// space. Unknown voxels outside those rays do not dilute registration overlap.
// An empty/missing cache must never be interpreted as unlimited map coverage.
struct CoverageCell {
    int32_t x=0,y=0,z=0;
    bool operator==(const CoverageCell &other)const {
        return x==other.x&&y==other.y&&z==other.z;
    }
};
struct CoverageHash {
    size_t operator()(const CoverageCell &v) const noexcept {
        size_t h=14695981039346656037ULL;
        for(const auto x:{v.x,v.y,v.z}) {
            h^=static_cast<size_t>(static_cast<uint32_t>(x));
            h*=1099511628211ULL;
        }
        return h;
    }
};
struct SceneCoverage {
    double leaf=1.;
    std::unordered_set<CoverageCell,CoverageHash> observed;
    bool contains(const Eigen::Vector3d &position) const {
        if(!position.allFinite()||!std::isfinite(leaf)||leaf<=0)return false;
        if(position.cwiseAbs().maxCoeff()>100000)return false;
        return observed.count({static_cast<int32_t>(std::floor(position.x()/leaf)),
                               static_cast<int32_t>(std::floor(position.y()/leaf)),
                               static_cast<int32_t>(std::floor(position.z()/leaf))})>0;
    }
};

struct Scene {
    Json metadata;
    Cloud::Ptr map{new Cloud};
    std::shared_ptr<const SceneCoverage> coverage;
    std::vector<Eigen::Vector3d> waypoints;
};
class Store {
public:
    explicit Store(std::filesystem::path directory);
    ~Store();
    Store(const Store&)=delete;
    Store& operator=(const Store&)=delete;
    Scene load(bool require_mission) const;
    Scene snapshot(const std::filesystem::path &source,const Json &reference) const;
    void saveMission(const Scene &scene,const std::vector<Eigen::Vector3d> &points) const;
    static bool freeWaypoint(const Cloud::ConstPtr &map,const Eigen::Vector3d &point,double clearance);
    static Cloud::Ptr readCloud(const std::filesystem::path &file);
    static Cloud::Ptr downsample(const Cloud::ConstPtr &cloud,double leaf,size_t limit=1000000);
    static std::string digest(const std::filesystem::path &file);
    const std::filesystem::path &directory() const{return directory_;}
private:
    std::filesystem::path directory_;
    int lock_=-1;
};

struct Match {
    bool accepted=false;
    Pose scene_from_ego=Pose::Identity();
    double rms=0,overlap=0,geometry=0;
    double coverage_fraction=1.,raw_overlap=0.;
    double euclidean_rms=0,correction_m=0,correction_rad=0,surface_support=0,directional_overlap=0;
    // Fixed-surface diagnostic counters; do not change quality acceptance gates.
    size_t surface_sample_points=0,near_map_points=0,valid_source_normals=0,
           valid_target_normals=0,aligned_surface_normals=0,matched_surface_points=0;
    std::string metric="euclidean";
    std::string reason;
};
// Source points and center are in the CURRENT PX4/EGO ENU frame; target points
// are in the persistent scene frame. Never feed the resulting pose back to PX4.
Match registerCloud(const Cloud::ConstPtr &source,const Cloud::ConstPtr &map,
                    const Pose &guess,const Eigen::Vector3d &center,
                    const SceneCoverage *coverage=nullptr);
// Flight monitoring evaluates the already frozen frame. It never applies a
// newly fitted transform to the mission, map TF, or PX4 navigation frame.
Match verifyCloud(const Cloud::ConstPtr &source,const Cloud::ConstPtr &map,
                  const Pose &frozen,const Eigen::Vector3d &center,
                  const SceneCoverage *coverage=nullptr);
// Only while stopped behind a closed gate: fit a bounded new navigation-frame
// relation, then independently validate surface geometry before confirmation.
Match recoverCloud(const Cloud::ConstPtr &source,const Cloud::ConstPtr &map,
                   const Pose &previous,const Eigen::Vector3d &center,
                   const SceneCoverage *coverage=nullptr);
Pose geographicGuess(const Json &stored,const Json &current);
}
