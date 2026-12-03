#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace px4_collision_assist::realtime {
using Vec = Eigen::Vector3d;
constexpr double pi = 3.14159265358979323846;
constexpr uint16_t unknown = UINT16_MAX;
using Distances = std::array<uint16_t,72>;

// The native FAST-LIO world may be tilted. Its estimated gravity, not world Z,
// defines horizontal; the projected vehicle forward axis defines heading.
inline Eigen::Matrix3d levelFrd(const Eigen::Matrix3d &world_body, const Vec &gravity) {
  if (!gravity.allFinite() || gravity.norm()<1 || !world_body.allFinite())
    throw std::invalid_argument("Invalid gravity/attitude");
  const Vec up=-gravity.normalized();
  Vec forward=world_body.col(0)-up*up.dot(world_body.col(0));
  if (forward.norm()<.1) throw std::invalid_argument("Vehicle heading is vertical");
  forward.normalize();
  Eigen::Matrix3d result;
  result.row(0)=forward.transpose();
  result.row(1)=forward.cross(up).transpose();
  result.row(2)=-up.transpose();
  return result;
}

struct Config {
  double output_range=3., observation_range=100.;
  double height_above=.6, height_below=.45, inflation=.4, free_margin=.15;
  int free_subbins=3;
  void validate() const {
    for(double v:{output_range,observation_range,height_above,height_below,inflation,free_margin})
      if(!std::isfinite(v)||v<0) throw std::invalid_argument("Nonfinite/negative horizontal geometry");
    if(output_range<1||output_range>15||observation_range<output_range||observation_range>150||
       height_above<=0||height_below<=0||inflation>1.5||free_subbins<3||free_subbins>5)
      throw std::invalid_argument("Invalid horizontal geometry");
  }
};

class Projection {
public:
  explicit Projection(Config c):cfg(c) {cfg.validate();obstacles.fill(unknown);measured.fill(unknown);cells.fill(0);}
  // Coordinates are relative to the CURRENT vehicle centre, level FRD.
  // Every endpoint is a real return. No synthetic no-return beams are used.
  void add(const Vec &origin,const Vec &endpoint,bool allow_free,double origin_uncertainty=0.) {
    if(!origin.allFinite()||!endpoint.allFinite()||!std::isfinite(origin_uncertainty)||origin_uncertainty<0)return;
    const Vec ray=endpoint-origin;const double length=ray.norm();
    if(length<.01||length>cfg.observation_range)return;
    const double distance=endpoint.head<2>().norm();
    if(endpoint.z()>=-cfg.height_above && endpoint.z()<=cfg.height_below && distance<=cfg.output_range) {
      ++horizontal_hits;
      const double angle=std::atan2(endpoint.y(),endpoint.x());
      const double half=distance<=cfg.inflation?pi:std::asin(cfg.inflation/distance)+pi/72;
      const auto cm=distance<.20?uint16_t(0):uint16_t(std::clamp(std::floor(distance*100.),0.,cfg.output_range*100.));
      const auto index=size_t((std::llround(angle/(2*pi/72))+72)%72);
      measured[index]=std::min(measured[index],cm);
      for(size_t i=0;i<72;++i)
        if(std::abs(std::remainder(i*2*pi/72-angle,2*pi))<=half)
          obstacles[i]=std::min(obstacles[i],cm);
    }
    if(!allow_free)return;
    // Shrink the measured height slab by scan-motion uncertainty. A ray aimed
    // at the floor/ceiling only proves clearance until it leaves this slab.
    const double upper=-cfg.height_above+origin_uncertainty;
    const double lower=cfg.height_below-origin_uncertainty;
    if(upper>=lower||origin.z()<upper||origin.z()>lower)return;
    const Vec direction=ray/length;
    double extent=std::max(0.,length-cfg.free_margin-origin_uncertainty);
    if(direction.z()>1e-9)extent=std::min(extent,(lower-origin.z())/direction.z());
    if(direction.z()<-1e-9)extent=std::min(extent,(upper-origin.z())/direction.z());
    const double clearance=extent*direction.head<2>().norm()-origin.head<2>().norm()-cfg.free_margin;
    if(clearance<cfg.output_range)return;
    const double horizontal=ray.head<2>().norm();
    if(horizontal<=origin_uncertainty)return;
    const double angular_error=std::asin(std::min(1.,origin_uncertainty/horizontal))*180/pi;
    const double degrees=std::atan2(direction.y(),direction.x())*180/pi;
    for(int k=int(std::floor(degrees));k<=int(std::ceil(degrees));++k) {
      if(std::abs(degrees-k)+angular_error>.55)continue;
      const auto i=size_t((k%360+360)%360);
      cells[i]=std::max(cells[i],uint16_t(std::min(65000.,std::floor(clearance*100.))));
    }
  }
  Distances finish() const {
    Distances result;result.fill(unknown);
    const auto max_cm=uint16_t(std::floor(cfg.output_range*100.));
    for(int i=0;i<72;++i) {
      // Inflation tightens measured directions; it must never turn an unseen
      // neighbouring direction into an apparently observed distance.
      if(measured[size_t(i)]!=unknown){result[size_t(i)]=std::min(measured[size_t(i)],obstacles[size_t(i)]);continue;}
      int count=0;bool left=false,right=false;
      for(int k=-2;k<=2;++k)if(cells[size_t((i*5+k+360)%360)]>=max_cm) {
        ++count;if(k==-2)left=true;if(k==2)right=true;
      }
      if(count>=cfg.free_subbins&&left&&right)result[size_t(i)]=std::min(uint16_t(max_cm+1),obstacles[size_t(i)]);
    }
    return result;
  }
  size_t horizontal_hits=0;
private:
  Config cfg;
  Distances obstacles,measured;
  std::array<uint16_t,360> cells;
};
} // namespace px4_collision_assist::realtime
