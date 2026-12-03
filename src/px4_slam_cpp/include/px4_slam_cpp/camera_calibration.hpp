#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace px4_slam_cpp {

inline geometry_msgs::msg::TransformStamped cameraTransform(
    const std::string &parent, const std::string &child,
    const std::vector<double> &xyz, const std::vector<double> &rpy) {
  if (parent.empty() || child.empty() || parent == child || parent.front() == '/' || child.front() == '/')
    throw std::invalid_argument("Camera TF requires distinct, nonempty frame names without a leading slash");
  if (xyz.size() != 3 || rpy.size() != 3 ||
      !std::all_of(xyz.begin(), xyz.end(), [](double v) { return std::isfinite(v); }) ||
      !std::all_of(rpy.begin(), rpy.end(), [](double v) { return std::isfinite(v); }))
    throw std::invalid_argument("Camera translation and RPY must each contain three finite values");
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = parent;
  t.child_frame_id = child;
  t.transform.translation.x = xyz[0];
  t.transform.translation.y = xyz[1];
  t.transform.translation.z = xyz[2];
  tf2::Quaternion q;
  q.setRPY(rpy[0], rpy[1], rpy[2]);
  q.normalize();
  t.transform.rotation.x = q.x(); t.transform.rotation.y = q.y();
  t.transform.rotation.z = q.z(); t.transform.rotation.w = q.w();
  return t;
}

// Validate the actual sensor intrinsics. No replacement CameraInfo or fabricated
// acquisition timestamps are published; the Gazebo camera is the source of K/D/P.
inline std::string cameraInfoError(const sensor_msgs::msg::CameraInfo &c,
    const std::string &optical_frame, unsigned width, unsigned height, double hfov) {
  if (c.header.frame_id != optical_frame) return "OPTICAL_FRAME_MISMATCH";
  if (c.width != width || c.height != height) return "IMAGE_SIZE_MISMATCH";
  const auto finite = [](const auto &values) {
    return std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); });
  };
  if (!finite(c.k) || !finite(c.p) || !finite(c.r) || !finite(c.d)) return "NONFINITE_INTRINSICS";
  if (c.k[0] <= 0 || c.k[4] <= 0 || std::abs(c.k[8] - 1.0) > 1e-6 ||
      c.p[0] <= 0 || c.p[5] <= 0 || std::abs(c.p[10] - 1.0) > 1e-6 ||
      c.k[2] < 0 || c.k[2] >= c.width || c.k[5] < 0 || c.k[5] >= c.height)
    return "INVALID_PROJECTION";
  const double expected_focal = 0.5 * width / std::tan(0.5 * hfov);
  if (std::abs(c.k[0] - expected_focal) > expected_focal * 0.01 ||
      std::abs(c.k[4] - expected_focal) > expected_focal * 0.01)
    return "FOV_MISMATCH";
  if (c.distortion_model != "plumb_bob" || c.d.size() != 5 ||
      std::any_of(c.d.begin(), c.d.end(), [](double v) { return std::abs(v) > 1e-9; }))
    return "DISTORTION_MODEL_MISMATCH";
  return {};
}

}  // namespace px4_slam_cpp
