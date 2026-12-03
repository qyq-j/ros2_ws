#pragma once
#include <Eigen/Geometry>
#include <cmath>
namespace px4_slam_cpp {
// Source points must be transformed at acquisition time, not at merge time.
inline bool projectObstacle(const Eigen::Vector3d &sensor_point,
                            const Eigen::Isometry3d &world_sensor,
                            const Eigen::Isometry3d &body_sensor,
                            const Eigen::Vector3d &body_half_size,
                            Eigen::Vector3d &world_point) {
    if(!sensor_point.allFinite())return false;
    const Eigen::Vector3d body_point=body_sensor*sensor_point;
    if((body_point.cwiseAbs().array()<=body_half_size.array()).all())return false;
    world_point=world_sensor*sensor_point;
    return world_point.allFinite();
}
}
