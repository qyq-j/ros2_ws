#pragma once
// Simple Gazebo ray-cast raster across the entire 360 x 59 degree envelope.
// This is deliberately NOT a simulation of the Livox Mid-360S optical law.
// Each 0.1 s message covers all directions, with no multi-frame accumulation.
// The ROS publisher separately supplies the Livox-compatible CustomMsg schema.
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mid360s_gazebo {

struct ScanAngles {
  double azimuth_rad;
  double elevation_rad;
};

inline ScanAngles ScanAnglesForRay(uint32_t index_in_frame,
                                   uint32_t ray_attempts_per_frame) {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kVerticalFovDegrees = 59.0;
  constexpr double kHorizontalFovDegrees = 360.0;
  constexpr double kMinElevationDegrees = -7.0;
  if (ray_attempts_per_frame < 2) return {0.0, kMinElevationDegrees * kPi / 180.0};

  // Approximate square angular cells with an aspect of 360:59.
  // Example: 20,000 rays/frame -> 351 columns x 57 pitch samples.
  const uint32_t pitch_samples = std::clamp<uint32_t>(
      static_cast<uint32_t>(std::lround(std::sqrt(
          static_cast<double>(ray_attempts_per_frame) *
          kVerticalFovDegrees / kHorizontalFovDegrees))),
      2U, ray_attempts_per_frame);
  const uint32_t azimuth_columns =
      (ray_attempts_per_frame + pitch_samples - 1) / pitch_samples;
  const uint32_t index = index_in_frame % ray_attempts_per_frame;
  const uint32_t col = index / pitch_samples;
  const uint32_t row = index % pitch_samples;

  // Even 360-degree coverage and inclusive [-7,+52] elevation.
  // Direction order is a simple repeated raster, not a proprietary pattern.
  const double azimuth_degrees =
      360.0 * (static_cast<double>(col) + 0.5) / azimuth_columns;
  const double elevation_degrees =
      kMinElevationDegrees + kVerticalFovDegrees *
      static_cast<double>(row) / (pitch_samples - 1);
  return {azimuth_degrees * kPi / 180.0,
          elevation_degrees * kPi / 180.0};
}

}  // namespace mid360s_gazebo
