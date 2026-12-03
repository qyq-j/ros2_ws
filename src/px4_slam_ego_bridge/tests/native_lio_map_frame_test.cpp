#include <px4_slam_ego_bridge/native_lio_map_frame.hpp>
#include <Eigen/Geometry>
#include <cassert>
#include <cmath>

using namespace px4_slam_ego_bridge::native_lio_map;
int main() {
  const Eigen::Matrix3d base_imu = mountRpy(Eigen::Vector3d(0, .122173048, 0));
  // Inclined Mid360s / IMU (+7 deg), level carrier: leveling must remove
  // the installation angle, not relabel a tilted map as ENU.
  const Eigen::Matrix3d lio_imu = base_imu;
  auto level = levelFromLio(lio_imu, base_imu);
  assert((level-Eigen::Matrix3d::Identity()).norm()<1e-9);
  // FAST-LIO chose an arbitrarily tilted world at initialization.
  const Eigen::Matrix3d world_tilt =
      (Eigen::AngleAxisd(.09, Eigen::Vector3d::UnitX()) *
       Eigen::AngleAxisd(-.07, Eigen::Vector3d::UnitY())).toRotationMatrix();
  const Eigen::Matrix3d tilted_imu = world_tilt * base_imu;
  level = levelFromLio(tilted_imu, base_imu);
  assert(((level*tilted_imu*base_imu.transpose()) * Eigen::Vector3d::UnitZ() -
          Eigen::Vector3d::UnitZ()).norm() < 1e-9);
  assert(std::abs(Eigen::AngleAxisd(level).angle()) < .2);
  // A first-frame yaw of 80 degrees is arbitrary local heading and is not
  // erroneously converted to true geographic north.
  const Eigen::Matrix3d yaw =
      Eigen::AngleAxisd(80.0*M_PI/180., Eigen::Vector3d::UnitZ()).toRotationMatrix();
  level = levelFromLio(yaw*world_tilt*base_imu, base_imu);
  assert(((level*yaw*world_tilt) * Eigen::Vector3d::UnitZ() -
          Eigen::Vector3d::UnitZ()).norm()<1e-9);
  return 0;
}
