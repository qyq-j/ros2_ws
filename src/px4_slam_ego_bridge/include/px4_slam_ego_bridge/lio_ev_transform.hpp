#pragma once
// GNSS-denied LIO/EV geometry. FAST-LIO is T_lio_imu, not T_lio_base_link.
#include <Eigen/Geometry>
#include <cmath>

namespace px4_slam_ego_bridge::lio_ev {

inline Eigen::Isometry3d mount(double x, double y, double z,
                              double roll, double pitch, double yaw) {
  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
  tf.translation() = Eigen::Vector3d(x, y, z);
  tf.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                 Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                 Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  return tf;
}

inline Eigen::Isometry3d baseInLio(const Eigen::Isometry3d &imu_in_lio,
                                  const Eigen::Isometry3d &imu_in_base) {
  // T_lio_base = T_lio_imu * T_base_imu^-1
  return imu_in_lio * imu_in_base.inverse();
}

inline Eigen::Vector3d enuToNed(const Eigen::Vector3d &enu) {
  return Eigen::Vector3d(enu.y(), enu.x(), -enu.z());
}

inline Eigen::Quaterniond enuFluToNedFrd(const Eigen::Matrix3d &enu_from_flu) {
  Eigen::Matrix3d ned_from_enu;
  ned_from_enu << 0, 1, 0, 1, 0, 0, 0, 0, -1;
  Eigen::Matrix3d flu_from_frd = Eigen::Matrix3d::Identity();
  flu_from_frd(1, 1) = -1;
  flu_from_frd(2, 2) = -1;
  Eigen::Quaterniond q(ned_from_enu * enu_from_flu * flu_from_frd);
  q.normalize();
  return q;
}

// One fixed world-frame leveling: IMU acceleration at rest measures "up".
 // R_lio_imu rotates that observation into the LIO world. Minimal rotation
 // makes the measured gravity-opposite direction local +Z without inventing a
 // geographic yaw reference. Apply to BOTH pose translation and orientation.
inline Eigen::Matrix3d gravityLevelingRotation(
    const Eigen::Matrix3d &lio_from_imu,
    const Eigen::Vector3d &static_specific_force_imu) {
  const Eigen::Vector3d up_lio = lio_from_imu * static_specific_force_imu.normalized();
  return Eigen::Quaterniond::FromTwoVectors(up_lio, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

inline double rotationDistance(const Eigen::Matrix3d &a, const Eigen::Matrix3d &b) {
  return Eigen::AngleAxisd(a.transpose() * b).angle();
}
} // namespace px4_slam_ego_bridge::lio_ev
