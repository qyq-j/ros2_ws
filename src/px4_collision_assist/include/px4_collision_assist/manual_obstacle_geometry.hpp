#pragma once

#include <Eigen/Geometry>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace px4_collision_assist::manual_obstacle {
constexpr double pi = 3.14159265358979323846;
constexpr size_t sectors = 72;
constexpr uint16_t unknown = UINT16_MAX;
using Distances = std::array<uint16_t, sectors>;

struct Config {
  double range_min = .2, range_max = 30.;
  double height_above = .6, height_below = .45;
  double inflation_radius = .40;
  bool angular_inflation = true; // false only with PX4 CP_CORRIDOR swept-circle mode
  Eigen::Vector3d self_half_size{.36, .36, .20};
  void validate() const {
    for (double v : {range_min, range_max, height_above, height_below, inflation_radius})
      if (!std::isfinite(v) || v < 0) throw std::invalid_argument("Invalid obstacle geometry parameter");
    if (range_min <= 0 || range_max <= range_min || range_max > 650. ||
        height_above <= 0 || height_below <= 0 || !self_half_size.allFinite() ||
        (self_half_size.array() < 0).any()) throw std::invalid_argument("Invalid obstacle envelope");
  }
};

inline Eigen::Isometry3d mounting(const std::array<double, 6> &v) {
  for (double x : v) if (!std::isfinite(x)) throw std::invalid_argument("Nonfinite sensor mounting");
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() = Eigen::Vector3d(v[0], v[1], v[2]);
  t.linear() = (Eigen::AngleAxisd(v[5], Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(v[4], Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(v[3], Eigen::Vector3d::UnitX())).toRotationMatrix();
  return t;
}

// Input rotates body FLU into a gravity-aligned ROS world (NWU or ENU).
// Remove yaw, retain roll/pitch compensation; output axes are forward/right/down.
inline Eigen::Matrix3d levelFrdFromFlu(const Eigen::Quaterniond &attitude) {
  if (!attitude.coeffs().allFinite() || attitude.norm() < .5 || attitude.norm() > 1.5)
    throw std::invalid_argument("Invalid acquisition attitude");
  const Eigen::Matrix3d r = attitude.normalized().toRotationMatrix();
  const double yaw = std::atan2(r(1, 0), r(0, 0));
  return Eigen::Vector3d(1., -1., -1.).asDiagonal() *
    Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * r;
}

inline size_t sector(double clockwise_angle) {
  double a = std::fmod(clockwise_angle, 2*pi);
  if (a < 0) a += 2*pi;
  return static_cast<size_t>(std::floor(a/(2*pi/sectors))) % sectors;
}

class Projection {
public:
  explicit Projection(const Config &config) : config_(config) {
    config_.validate(); distances.fill(unknown); observed_.fill(unknown); envelope_.fill(unknown);
    free_rays_.fill(0); no_return_rays_.fill(0); return_sectors_.fill(false);
  }
  Distances distances;
  size_t accepted_points = 0;
  size_t valid_return_points = 0;
  size_t path_filled_sectors = 0;
  size_t no_return_filled_sectors = 0;
  size_t valid_no_return_rays = 0;

  void add(const Eigen::Vector3d &sensor_point, const Eigen::Isometry3d &body_sensor,
           const Eigen::Matrix3d &level_body) {
    if (!sensor_point.allFinite()) return;
    const double sensor_range = sensor_point.norm();
    if (sensor_range < config_.range_min || sensor_range > config_.range_max) return;
    const Eigen::Vector3d body = body_sensor * sensor_point;
    if ((body.cwiseAbs().array() <= config_.self_half_size.array()).all()) return;
    const Eigen::Vector3d p = level_body * body;
    if (p.z() < -config_.height_above || p.z() > config_.height_below) return;
    const double range = p.head<2>().norm();
    if (!std::isfinite(range) || range > config_.range_max) return;
    ++accepted_points;
    // Distances stay measured from the vehicle centre. CP_DIST must include
    // the vehicle radius; angular inflation protects the swept body footprint.
    const uint16_t cm = static_cast<uint16_t>(std::clamp(std::floor(range*100.), 0., config_.range_max*100.));
    const double angle = std::atan2(p.y(), p.x());
    const auto measured = static_cast<size_t>((std::llround(angle/(2*pi/sectors))+int64_t(sectors))%int64_t(sectors));
    observed_[measured] = std::min(observed_[measured], cm);
    if (!config_.angular_inflation) {
      // PX4 corridor mode expects measured radial bins, not artificial
      // copies of a nearby wall at different angles. It computes the
      // swept-circle radius itself using CP_DIST.
      distances[measured] = observed_[measured];
      return;
    }
    const double half = range <= config_.inflation_radius ? pi :
      std::asin(config_.inflation_radius/range) + 2*pi/sectors;
    for (size_t i = 0; i < sectors; ++i) {
      const double difference = std::remainder(i*2*pi/sectors-angle, 2*pi);
      if (std::abs(difference) <= half) envelope_[i] = std::min(envelope_[i], cm);
      // Inflation only tightens actually observed sectors. A neighbouring
      // obstacle does not prove that an unobserved ray is clear up to it.
      distances[i] = observed_[i] == unknown ? unknown : std::min(observed_[i], envelope_[i]);
    }
  }
  size_t known() const { return std::count_if(distances.begin(), distances.end(), [](uint16_t v){return v != unknown;}); }

  // Raw XYZ returns carry real sensor-to-hit paths even when their endpoints
  // are outside the collision-height slab. Keep angular coverage separate
  // from collision distance. Never manufacture missing or no-return beams.
  void addObservedReturn(const Eigen::Vector3d &endpoint,
                         const Eigen::Isometry3d &body_sensor,
                         const Eigen::Matrix3d &level_body,
                         bool use_hit_path = true) {
    if (!endpoint.allFinite()) return;
    const double length = endpoint.norm();
    // Accept distant valid returns up to the source maximum; allow 1 cm
    // for float XYZ rounding at the 100m simulated range boundary.
    if (!std::isfinite(length) || length < config_.range_min ||
        length > std::max(100.01, config_.range_max + .01)) return;
    const Eigen::Vector3d body = body_sensor * endpoint;
    if ((body.cwiseAbs().array() <= config_.self_half_size.array()).all()) return;
    const Eigen::Vector3d p = level_body * body;
    if (!p.allFinite()) return;
    ++valid_return_points;
    if (p.head<2>().norm() >= config_.range_min) {
      const double angle = std::atan2(p.y(), p.x());
      const size_t bin = static_cast<size_t>((std::llround(angle/(2*pi/sectors))
          + int64_t(sectors)) % int64_t(sectors));
      return_sectors_[bin] = true;
    }
    // Direct obstacle endpoints retain the original height and range filter.
    add(endpoint, body_sensor, level_body);
    // Use the previously observed segment only, clipped to the same slab,
    // and never extrapolate beyond an actual hit. No-return field not needed.
    if (use_hit_path) accumulateRay(endpoint, length, body_sensor, level_body);
  }
  size_t returnCoverage() const {
    return std::count(return_sectors_.begin(), return_sectors_.end(), true);
  }

  // Explicit hit/no-return mode remains available for legacy simulation.
  // A missing XYZ point is never evidence of free space. One-degree cells
  // require coverage across the whole five-degree output sector, not one ray.
  void addRay(const Eigen::Vector3d &endpoint, bool hit,
              const Eigen::Isometry3d &body_sensor, const Eigen::Matrix3d &level_body) {
    if (!endpoint.allFinite()) return;
    const double length = endpoint.norm();
    if (!std::isfinite(length) || length < config_.range_min ||
        length > std::max(100.01, config_.range_max + .01)) return;
    if (hit) {
      // Same full-return processing as the physical PointCloud2 path,
      // including self filtering and distant-hit path evidence.
      addObservedReturn(endpoint, body_sensor, level_body, true);
    } else {
      // Only explicit source-certified no-return rays reach this branch.
      ++valid_no_return_rays;
      accumulateRay(endpoint, length, body_sensor, level_body, true);
    }
  }

private:
  void accumulateRay(const Eigen::Vector3d &endpoint, double length,
                     const Eigen::Isometry3d &body_sensor,
                     const Eigen::Matrix3d &level_body,
                     bool no_return = false) {
    const Eigen::Vector3d origin = level_body * body_sensor.translation();
    const Eigen::Vector3d direction = level_body * body_sensor.linear() * endpoint / length;
    // Do not infer clearance through the ground, roof or an unobserved
    // vertical interval: clip the measured ray to the collision-height slab.
    if (origin.z() < -config_.height_above || origin.z() > config_.height_below) return;
    double extent = std::min(length,config_.range_max);
    if (direction.z() > 1e-9) extent = std::min(extent, (config_.height_below-origin.z())/direction.z());
    if (direction.z() < -1e-9) extent = std::min(extent, (-config_.height_above-origin.z())/direction.z());
    // Translation and centimetre quantisation margins make this a lower
    // bound on centre-referenced clearance, also at an offset sensor mount.
    const double clearance = extent*direction.head<2>().norm()-origin.head<2>().norm()-.02;
    if (!std::isfinite(clearance) || clearance < config_.range_min) return;
    const double angle = std::atan2(direction.y(),direction.x());
    // Gazebo's inclusive 360-sample scan has 359 angular intervals (1.0028
    // degrees). Use a bounded half-cell tolerance, including the 0/360 seam.
    const double degrees=angle*180/pi;
    for(int cell=int(std::floor(degrees));cell<=int(std::ceil(degrees));++cell) {
      if(std::abs(degrees-cell)>.55) continue;
      const size_t index=(cell+360)%360;
      const auto cm=static_cast<uint16_t>(std::floor(std::min(clearance,config_.range_max)*100.));
      free_rays_[index]=std::max(free_rays_[index],cm);
      if (no_return) no_return_rays_[index]=std::max(no_return_rays_[index],cm);
    }
  }

public:
  void finishRays() {
    path_filled_sectors = 0;
    no_return_filled_sectors = 0;
    for (size_t i=0;i<sectors;++i) {
      uint16_t clearance = unknown, no_return_clearance = unknown;
      for (int offset=-2;offset<=2;++offset) {
        const size_t cell=(int(i)*5+offset+360)%360;
        clearance = std::min(clearance,free_rays_[cell]);
        no_return_clearance = std::min(no_return_clearance,no_return_rays_[cell]);
      }
      if (clearance >= 150 && observed_[i] == unknown) {
        // Path-supported distance is a finite conservative constraint,
        // not proof that the swept 3D volume is empty. Preserve direct hits.
        // Require all five one-degree cells and the existing 1.5m threshold.
        observed_[i] = clearance;
        ++path_filled_sectors;
        if (no_return_clearance >= 150) ++no_return_filled_sectors;
      }
      distances[i] = observed_[i] == unknown ? unknown : std::min(observed_[i],envelope_[i]);
    }
  }
  size_t rayObserved() const {
    size_t result=0;
    for(size_t i=0;i<sectors;++i) {
      bool covered=true;
      for(int offset=-2;offset<=2;++offset) covered &= free_rays_[(int(i)*5+offset+360)%360] > 0;
      result += covered;
    }
    return result;
  }
private:
  Config config_;
  Distances observed_, envelope_;
  std::array<uint16_t,360> free_rays_, no_return_rays_;
  std::array<bool,sectors> return_sectors_;
};
}  // namespace px4_collision_assist::manual_obstacle
