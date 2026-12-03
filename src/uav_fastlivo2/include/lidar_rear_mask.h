#ifndef FAST_LIVO_LIDAR_REAR_MASK_H
#define FAST_LIVO_LIDAR_REAR_MASK_H

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

class LidarRearMask
{
public:
  // Center yaw, yaw half-width, minimum/maximum elevation, minimum/maximum range.
  inline static constexpr std::array<double, 6> default_sector = {180.0, 10.0, -15.0, 15.0, 0.0, 1.2};

  static bool validSector(const std::vector<double> &sector)
  {
    return sector.size() == default_sector.size() &&
           std::all_of(sector.begin(), sector.end(), [](double value) { return std::isfinite(value); }) &&
           std::abs(sector[0]) <= 360.0 && sector[1] > 0.0 && sector[1] <= 180.0 &&
           sector[2] >= -90.0 && sector[3] <= 90.0 && sector[2] <= sector[3] &&
           sector[4] >= 0.0 && sector[4] < sector[5];
  }

  explicit LidarRearMask(const std::vector<double> &sector)
  {
    if (!validSector(sector)) throw std::invalid_argument("invalid LiDAR rear mask sector");
    constexpr double radians = 0.017453292519943295;
    center_x_ = std::cos(sector[0] * radians);
    center_y_ = std::sin(sector[0] * radians);
    min_yaw_cos_ = std::cos(sector[1] * radians);
    min_elevation_sin_ = std::sin(sector[2] * radians);
    max_elevation_sin_ = std::sin(sector[3] * radians);
    min_range_squared_ = sector[4] * sector[4];
    max_range_squared_ = sector[5] * sector[5];
  }

  bool contains(double x, double y, double z) const
  {
    const double horizontal_squared = x * x + y * y;
    const double range_squared = horizontal_squared + z * z;
    if (!std::isfinite(range_squared) || horizontal_squared == 0.0 ||
        range_squared < min_range_squared_ || range_squared > max_range_squared_) return false;

    const double horizontal = std::sqrt(horizontal_squared);
    // Dot product with the central bearing handles the ±180 degree seam.
    if (x * center_x_ + y * center_y_ < horizontal * min_yaw_cos_) return false;
    const double range = std::sqrt(range_squared);
    return z >= range * min_elevation_sin_ && z <= range * max_elevation_sin_;
  }

private:
  double center_x_, center_y_, min_yaw_cos_;
  double min_elevation_sin_, max_elevation_sin_;
  double min_range_squared_, max_range_squared_;
};

#endif
