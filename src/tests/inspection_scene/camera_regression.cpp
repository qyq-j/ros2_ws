#include <px4_slam_cpp/camera_calibration.hpp>
#include <tf2/LinearMath/Transform.h>
#include <cassert>
#include <iostream>
#include <limits>

static tf2::Transform transform(const geometry_msgs::msg::TransformStamped &t) {
  const auto &q = t.transform.rotation; const auto &p = t.transform.translation;
  return tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(p.x, p.y, p.z));
}

int main() {
  using namespace px4_slam_cpp;
  const auto mount = transform(cameraTransform("base_link", "camera", {.28, 0, .02}, {0, 0, 0}));
  const auto lens = transform(cameraTransform("camera", "optical", {.032, 0, 0}, {-M_PI_2, 0, -M_PI_2}));
  const auto base_from_optical = mount * lens;
  assert((base_from_optical.getOrigin() - tf2::Vector3(.312, 0, .02)).length() < 1e-10);
  // Physical forward projects to optical Z, right to X, down to Y.
  const auto rotation = base_from_optical.getBasis().transpose();
  assert((rotation * tf2::Vector3(1,0,0) - tf2::Vector3(0,0,1)).length() < 1e-10);
  assert((rotation * tf2::Vector3(0,-1,0) - tf2::Vector3(1,0,0)).length() < 1e-10);
  assert((rotation * tf2::Vector3(0,0,-1) - tf2::Vector3(0,1,0)).length() < 1e-10);
  sensor_msgs::msg::CameraInfo info;
  info.header.frame_id = "optical"; info.width = 1280; info.height = 720;
  info.k = {640,0,640, 0,640,360, 0,0,1};
  info.p = {640,0,640,0, 0,640,360,0, 0,0,1,0};
  info.r = {1,0,0, 0,1,0, 0,0,1}; info.d.assign(5, 0);
  info.distortion_model = "plumb_bob";
  assert(cameraInfoError(info, "optical", 1280, 720, M_PI_2).empty());
  // A LiDAR return 1m forward of the lidar at base z=0.08 must be in
  // the image upper centre; the lens is ahead and below the lidar.
  const tf2::Vector3 lidar_return_in_base(1, 0, .08);
  const auto p = base_from_optical.inverse() * lidar_return_in_base;
  assert(std::abs(p.z() - .688) < 1e-10 && std::abs(p.y() + .06) < 1e-10);
  const double u = info.k[0]*p.x()/p.z()+info.k[2], v = info.k[4]*p.y()/p.z()+info.k[5];
  assert(std::abs(u - 640) < 1e-8 && v > 300 && v < 310);
  auto invalid = info; invalid.header.frame_id = "camera";
  assert(cameraInfoError(invalid, "optical", 1280, 720, M_PI_2) == "OPTICAL_FRAME_MISMATCH");
  invalid = info; invalid.k[0] = std::numeric_limits<double>::quiet_NaN();
  assert(cameraInfoError(invalid, "optical", 1280, 720, M_PI_2) == "NONFINITE_INTRINSICS");
  invalid = info; invalid.k[0] = 0;
  assert(cameraInfoError(invalid, "optical", 1280, 720, M_PI_2) == "INVALID_PROJECTION");
  invalid = info; invalid.k[0] *= .5;
  assert(cameraInfoError(invalid, "optical", 1280, 720, M_PI_2) == "FOV_MISMATCH");
  invalid = info; invalid.width = 640;
  assert(cameraInfoError(invalid, "optical", 1280, 720, M_PI_2) == "IMAGE_SIZE_MISMATCH");
  invalid = info; invalid.d[0] = .2;
  assert(cameraInfoError(invalid, "optical", 1280, 720, M_PI_2) == "DISTORTION_MODEL_MISMATCH");
  for (const auto &xyz : {std::vector<double>{0,0}, std::vector<double>{0,NAN,0}}) {
    bool rejected = false;
    try { cameraTransform("base", "optical", xyz, {0,0,0}); }
    catch (const std::invalid_argument &) { rejected = true; }
    assert(rejected);
  }
  std::cout << "PASS camera optical axis, LiDAR projection, invalid extrinsics and CameraInfo rejection\n";
}
