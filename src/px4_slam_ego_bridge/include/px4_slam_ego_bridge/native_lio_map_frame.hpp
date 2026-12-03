#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace px4_slam_ego_bridge {
namespace native_lio_map {
// A deterministic, rotation-only local gauge for an independent LIO archive.
// The GNSS-free acquisition gate verifies the vehicle is disarmed and static
// before recording. The first accepted LIO IMU attitude must therefore
// describe a LEVEL vehicle. Remove only the world tilt; yaw is arbitrary.
// WARNING: this is not true geographic ENU, and must be documented as a
// fixed local gravity-level frame rather than an absolute compass reference.
inline Eigen::Matrix3d levelFromLio(
    const Eigen::Matrix3d &lio_from_imu,
    const Eigen::Matrix3d &base_from_imu) {
  if (!lio_from_imu.allFinite() || !base_from_imu.allFinite())
    throw std::invalid_argument("Non-finite LIO/IMU mounting");
  const Eigen::Vector3d up_lio =
      lio_from_imu * base_from_imu.transpose() * Eigen::Vector3d::UnitZ();
  if (!up_lio.allFinite() || up_lio.norm() < 0.99 || up_lio.norm() > 1.01)
    throw std::invalid_argument("Invalid initial body up direction");
  return Eigen::Quaterniond::FromTwoVectors(
      up_lio.normalized(), Eigen::Vector3d::UnitZ()).toRotationMatrix();
}
inline Eigen::Matrix3d mountRpy(const Eigen::Vector3d &rpy) {
  if (!rpy.allFinite()) throw std::invalid_argument("Non-finite mounting RPY");
  return (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
}
} // namespace native_lio_map
} // namespace px4_slam_ego_bridge
