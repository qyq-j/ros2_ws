#pragma once
#include <px4_collision_assist/manual_obstacle_geometry.hpp>
#include <string>

namespace px4_collision_assist::manual_obstacle {
struct DiagnosticConfig {
  double clearance = .60, delay = .4, deceleration = 2.;
  double probe_half_angle_deg = 10., release_hysteresis = .02;
  double preview = 0., warning_horizon = 1.5, manual_speed = 1.5;
  void validate() const {
    for (double v : {clearance, delay, deceleration, probe_half_angle_deg, release_hysteresis, preview, warning_horizon, manual_speed})
      if (!std::isfinite(v) || v < 0) throw std::invalid_argument("Diagnostic parameters must be finite and nonnegative");
    if (clearance <= 0 || clearance > 15 || delay > 1 || deceleration <= 0 ||
        probe_half_angle_deg > 45 || release_hysteresis > 5 || preview > 2 || warning_horizon > 5 || manual_speed <= 0 || manual_speed > 20)
      throw std::invalid_argument("Invalid diagnostic bounds: clearance (0,15], delay [0,1], deceleration >0, cone [0,45], hysteresis [0,5], preview [0,2], warning [0,5], speed (0,20]");
  }
};

inline double stoppingDistance(double closing, const DiagnosticConfig &config, double body_radius) {
  return std::max(config.clearance,body_radius)+closing*(config.delay+config.preview)+
    closing*closing/(2*config.deceleration);
}

inline double warningDistance(double closing, const DiagnosticConfig &config, double body_radius) {
  return std::max(stoppingDistance(closing,config,body_radius),
                  std::max(config.clearance,body_radius)+closing*config.warning_horizon);
}

struct DirectionProbe {
  size_t known = 0, total = 0;
  double nearest = INFINITY, closing = 0, stopping = 0;
  double coverage() const { return total ? double(known)/total : 0.; }
};

inline DirectionProbe probeDirection(const Distances &distances, double angle,
                                    const Eigen::Vector2d &velocity, const DiagnosticConfig &config,
                                    double body_radius) {
  config.validate();
  if (!std::isfinite(angle) || !velocity.allFinite()) throw std::invalid_argument("Invalid direction or velocity");
  DirectionProbe result;
  const double half = config.probe_half_angle_deg*pi/180. + pi/sectors;
  for (size_t i=0;i<sectors;++i) {
    const double a = i*2*pi/sectors;
    if (std::abs(std::remainder(a-angle,2*pi)) > half+1e-10) continue;
    ++result.total;
    result.closing = std::max(result.closing, velocity.dot(Eigen::Vector2d(std::cos(a),std::sin(a))));
    if (distances[i] != unknown) { ++result.known; result.nearest = std::min(result.nearest, distances[i]*.01); }
  }
  result.stopping = stoppingDistance(result.closing,config,body_radius);
  return result;
}

struct EarlyWarning {
  std::string state = "UNKNOWN_DIRECTION";
  bool active = false;
  double distance = 0., time_to_clearance = INFINITY;
};

inline EarlyWarning earlyWarning(const DirectionProbe &probe, double requested_speed,
                                 const DiagnosticConfig &config, double body_radius) {
  config.validate();
  if(!std::isfinite(requested_speed)||requested_speed<0) throw std::invalid_argument("Invalid expected speed");
  const double closing=std::max(probe.closing,requested_speed);
  EarlyWarning result;result.distance=warningDistance(closing,config,body_radius);
  if(!probe.known) return result;
  if(closing>1e-3) result.time_to_clearance=std::max(0.,probe.nearest-std::max(config.clearance,body_radius))/closing;
  if(probe.nearest<=probe.stopping) {result.state="BRAKING_ENVELOPE";result.active=true;}
  else if(probe.nearest<=result.distance) {result.state="EARLY_WARNING";result.active=true;}
  else if(probe.known==probe.total&&probe.total) result.state="CLEAR";
  return result;
}

class RiskLatch {
public:
  std::string assess(const DirectionProbe &probe, double angle, double hysteresis) {
    // Keep one angular anchor across small joystick jitter, including the
    // 0/360 degree seam. Reset only after a deliberate change exceeding a bin.
    if (!have_direction_ || std::abs(std::remainder(angle-anchor_angle_,2*pi)) > 2*pi/sectors) {
      blocked_ = false; anchor_angle_ = angle; have_direction_ = true;
    }
    // Enter immediately; require a spatial margin to release, without delaying
    // publication of close returns or inventing data in unknown directions.
    if (probe.known && probe.nearest <= probe.stopping) blocked_ = true;
    else if (probe.known && probe.nearest > probe.stopping+hysteresis) blocked_ = false;
    if (blocked_ && probe.known) return "OBSTACLE_IN_REQUESTED_DIRECTION";
    if (probe.known != probe.total || !probe.total) return "UNKNOWN_DIRECTION";
    return "CLEAR_WITHIN_OBSERVED_RANGE";
  }
  void reset() { blocked_ = false; have_direction_ = false; }
private:
  bool blocked_ = false;
  bool have_direction_ = false;
  double anchor_angle_ = 0.;
};
}  // namespace px4_collision_assist::manual_obstacle
