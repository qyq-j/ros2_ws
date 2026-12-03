#include <cassert>
#include <cmath>
#include <Eigen/Geometry>
#include "px4_slam_ego_bridge/lio_ev_transform.hpp"

int main() {
  using namespace px4_slam_ego_bridge::lio_ev;
  const auto base_to_imu = mount(.08, 0, .08, 0, .122173048, 0);
  const auto world_to_base = mount(3, 4, 2, 0, 0, .7);
  const auto world_to_imu = world_to_base * base_to_imu;
  const auto recovered = baseInLio(world_to_imu, base_to_imu);
  assert((recovered.translation() - world_to_base.translation()).norm() < 1e-9);
  assert(rotationDistance(recovered.linear(), world_to_base.linear()) < 1e-7);
  const auto position = enuToNed(Eigen::Vector3d(3, 4, 2));
  assert((position - Eigen::Vector3d(4, 3, -2)).norm() < 1e-9);
  // Fixed local NED axis convention: LIO ENU x=east, y=north, z=up,
  // aircraft body FLU x=forward, y=left, z=up. No GPS true-north assumption.
  const Eigen::Quaterniond q = enuFluToNedFrd(Eigen::Matrix3d::Identity());
  const Eigen::Vector3d forward_ned = q.toRotationMatrix() * Eigen::Vector3d::UnitX();
  assert((forward_ned - Eigen::Vector3d(0, 1, 0)).norm() < 1e-9);
  assert(std::abs(q.norm() - 1.0) < 1e-9);
  // ENU east-forward at zero yaw becomes local NED yaw +90 deg.
  assert(std::abs(std::atan2(forward_ned.y(), forward_ned.x()) - M_PI / 2) < 1e-9);
  const Eigen::Quaterniond north = enuFluToNedFrd(
      Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix());
  const Eigen::Vector3d north_forward = north.toRotationMatrix() * Eigen::Vector3d::UnitX();
  assert((north_forward - Eigen::Vector3d(1, 0, 0)).norm() < 1e-9);

  // Simulate a leveled aircraft with a LiDAR/IMU physically pitched down
  // 7 degrees, but a FAST-LIO world tilted about two independent axes.
  // Acceleration at rest is measured in the IMU body frame. No EKF2/PX4
  // reference pose is required and no arbitrary pitch correction is applied.
  const auto true_base_in_level = mount(2, -3, 1, 0, 0, .7);
  const Eigen::Matrix3d tilted_lio_from_level =
      (Eigen::AngleAxisd(.09, Eigen::Vector3d::UnitX()) *
       Eigen::AngleAxisd(-.07, Eigen::Vector3d::UnitY())).toRotationMatrix();
  const Eigen::Isometry3d tilted_lio_from_imu =
      Eigen::Isometry3d(tilted_lio_from_level) * true_base_in_level * base_to_imu;
  const Eigen::Vector3d imu_rest_acc =
      base_to_imu.linear().transpose() * Eigen::Vector3d::UnitZ() * 9.81;
  const Eigen::Matrix3d level_from_lio =
      gravityLevelingRotation(tilted_lio_from_imu.linear(), imu_rest_acc);
  const Eigen::Isometry3d tilted_base = baseInLio(tilted_lio_from_imu, base_to_imu);
  const Eigen::Matrix3d leveled_base_rotation = level_from_lio * tilted_base.linear();
  assert((leveled_base_rotation * Eigen::Vector3d::UnitZ() -
          Eigen::Vector3d::UnitZ()).norm() < 1e-8);
  assert(std::abs(leveled_base_rotation(2, 0)) < 1e-8);
  assert(std::abs(leveled_base_rotation(2, 1)) < 1e-8);
  assert((level_from_lio * tilted_base.translation() -
          level_from_lio * tilted_lio_from_imu.translation() +
          leveled_base_rotation * base_to_imu.translation()).norm() < 1e-8);
  return 0;
}
