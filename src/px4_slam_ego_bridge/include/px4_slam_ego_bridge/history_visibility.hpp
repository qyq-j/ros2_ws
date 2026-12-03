#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace px4_slam_ego_bridge {
// Planning-only evidence. Absence of a return is UNKNOWN, never FREE. Only a
// real ray reaching beyond the historical voxel can contradict its occupancy.
class HistoryVisibility {
public:
  struct Config {
    double voxel=.30, free_margin=.70, hit_margin=.45;
    int observations=3;
    double min_range=1.,max_range=30.;
  };
  enum Evidence { UNKNOWN, FREE, OCCUPIED, OCCLUDED };
  using Point=Eigen::Vector3d;
  struct Key {
    int x,y,z;
    bool operator==(const Key &b)const{return x==b.x&&y==b.y&&z==b.z;}
  };
  struct Hash {
    size_t operator()(const Key &k)const {
      return (size_t(uint32_t(k.x))*73856093u)^(size_t(uint32_t(k.y))*19349663u)^(size_t(uint32_t(k.z))*83492791u);
    }
  };
  struct State {
    double log_odds=1.38629436112,first_free=0,last=0;
    int frees=0;
    bool cleared=false;
  };
  static bool valid(const Config &c) {
    return std::isfinite(c.voxel)&&c.voxel>=.15&&c.voxel<=.6&&
      std::isfinite(c.free_margin)&&c.free_margin>=.5&&c.free_margin<=2.&&
      c.observations>=3&&c.observations<=20;
  }
  bool configure(const Config &c) {
    if(!valid(c))return false;
    if(c.voxel!=config_.voxel||c.free_margin!=config_.free_margin||c.observations!=config_.observations)clear();
    config_=c;return true;
  }
  void clear(){states_.clear();last_stamp_=0;}
  Key key(const Point &p)const {
    return {int(std::floor(p.x()/config_.voxel)),int(std::floor(p.y()/config_.voxel)),int(std::floor(p.z()/config_.voxel))};
  }
  bool suppressed(const Point &p)const {
    const auto it=states_.find(key(p));return it!=states_.end()&&it->second.cleared;
  }
  void prune(double stamp,const Point &center) {
    if(!std::isfinite(stamp)||!center.allFinite())return;
    for(auto it=states_.begin();it!=states_.end();) {
      const Point p((it->first.x+.5)*config_.voxel,(it->first.y+.5)*config_.voxel,(it->first.z+.5)*config_.voxel);
      if(stamp-it->second.last>120.||(p-center).norm()>80.)it=states_.erase(it);else ++it;
    }
  }
  size_t size()const{return states_.size();}
  double lastStamp()const{return last_stamp_;}
  size_t freeCount()const {size_t n=0;for(const auto &s:states_)n+=s.second.cleared;return n;}

  // sensor_to_map is the EXACT acquisition-time transform. One scan updates a
  // voxel once, independently of map publication rate and history republishing.
  template<class RawCloud,class HistoryCloud>
  bool observe(const RawCloud &raw,const HistoryCloud &history,
               const Eigen::Isometry3d &sensor_to_map,double stamp,const Point &center) {
    if(!std::isfinite(stamp)||stamp<=0||!sensor_to_map.matrix().allFinite()||stamp<=last_stamp_)return false;
    std::vector<Beam> bins(azimuth_bins*elevation_bins);
    size_t returns=0;
    for(const auto &p:raw) {
      const Point v(p.x,p.y,p.z);const double range=v.norm();
      // Gazebo can encode no-hit samples at maximum range. They supply NO
      // negative evidence; neither do NaNs, empty scans or body returns.
      if(!v.allFinite()||range<.2||range>=config_.max_range-.05)continue;
      const Point direction=v/range;const auto cell=angularCell(direction);
      auto &beam=bins[cell.second*azimuth_bins+cell.first];
      if(range<beam.range){beam.range=range;beam.direction=direction;}
      ++returns;
    }
    if(!returns)return false;
    last_stamp_=stamp;
    prune(stamp,center);
    const auto map_to_sensor=sensor_to_map.inverse();
    // Aggregate conservatively: an occluded/hit/unknown member in a voxel
    // vetoes clearing that voxel. Do not let point ordering decide occupancy.
    std::unordered_map<Key,Evidence,Hash> decisions;
    for(const auto &p:history) {
      const Point world(p.x,p.y,p.z);if(!world.allFinite())continue;
      const auto k=key(world);const auto found=decisions.find(k);
      if(found!=decisions.end()&&found->second==OCCUPIED)continue;
      const auto evidence=classify(map_to_sensor*world,bins);
      if(found==decisions.end())decisions.emplace(k,evidence);
      else if(evidence==OCCUPIED||(evidence!=FREE&&found->second==FREE))found->second=evidence;
    }
    for(const auto &item:decisions) {
      if(item.second==UNKNOWN||item.second==OCCLUDED)continue;
      auto found=states_.find(item.first);
      // Bounded memory. On saturation keep unknown history conservatively.
      if(found==states_.end()) {
        if(item.second!=FREE||states_.size()>=100000)continue;
        found=states_.emplace(item.first,State{}).first;
      }
      auto &state=found->second;
      if(item.second==OCCUPIED) {state=State{};state.last=stamp;continue;}
      if(!state.cleared&&stamp-state.last>.6){state=State{};}
      if(!state.frees)state.first_free=stamp;
      ++state.frees;state.last=stamp;state.log_odds=std::max(-4.,state.log_odds-.9);
      if(state.frees>=config_.observations&&stamp-state.first_free>=.149&&state.log_odds<=-.5)state.cleared=true;
    }
    return true;
  }
private:
  static constexpr int azimuth_bins=360,elevation_bins=180;
  static constexpr double pi=3.14159265358979323846;
  struct Beam {Point direction=Point::Zero();double range=INFINITY;};
  static std::pair<int,int> angularCell(const Point &v) {
    return {std::clamp(int((std::atan2(v.y(),v.x())+pi)/(2*pi)*azimuth_bins),0,azimuth_bins-1),
      std::clamp(int((std::asin(std::clamp(v.z(),-1.,1.))+pi/2)/pi*elevation_bins),0,elevation_bins-1)};
  }
  Evidence classify(const Point &p,const std::vector<Beam> &bins)const {
    const double range=p.norm();
    if(!p.allFinite()||range<config_.min_range||range>=config_.max_range-config_.free_margin)return UNKNOWN;
    const Point direction=p/range;const auto cell=angularCell(direction);
    const double tube=std::max(.12,config_.voxel*.5);
    const double angular=std::asin(std::min(.9,config_.hit_margin/range));
    // Longitude expands near the poles; retain correct visibility at all FOVs.
    const int de=std::min(elevation_bins,int(std::ceil(angular/pi*elevation_bins))+1);
    const double horizontal=std::hypot(direction.x(),direction.y());
    const int da=std::min(azimuth_bins/2,int(std::ceil(angular/std::max(.001,horizontal)/(2*pi)*azimuth_bins))+1);
    bool free_ray=false,occluded=false;
    for(int e=std::max(0,cell.second-de);e<=std::min(elevation_bins-1,cell.second+de);++e)
      for(int a=cell.first-da;a<=cell.first+da;++a) {
        const auto &beam=bins[e*azimuth_bins+(a+azimuth_bins)%azimuth_bins];
        if(!std::isfinite(beam.range))continue;
        const double along=p.dot(beam.direction);if(along<=0)continue;
        const double lateral2=std::max(0.,range*range-along*along);
        if(lateral2>config_.hit_margin*config_.hit_margin)continue;
        // Only a surface at this voxel restores its occupancy. Foreground
        // occlusion vetoes clearing but cannot resurrect an already disproved
        // obstacle behind it: occlusion supplies no information about that voxel.
        if(std::fabs(beam.range-along)<=config_.hit_margin)return OCCUPIED;
        if(beam.range<along-config_.hit_margin)occluded=true;
        if(lateral2<=tube*tube&&beam.range>along+config_.free_margin)free_ray=true;
      }
    return occluded?OCCLUDED:free_ray?FREE:UNKNOWN;
  }
  Config config_;
  double last_stamp_=0;
  std::unordered_map<Key,State,Hash> states_;
};
} // namespace px4_slam_ego_bridge
