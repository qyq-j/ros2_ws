#include <px4_collision_assist/manual_obstacle_geometry.hpp>
#include <px4_collision_assist/manual_obstacle_assessment.hpp>
#include <cassert>
#include <iostream>
#include <vector>

namespace mo=px4_collision_assist::manual_obstacle;
int main() {
  const auto mount=mo::mounting({.08,0.,.08,0.,.122173048,0.});
  mo::Config config;
  const auto q=Eigen::Quaterniond(Eigen::AngleAxisd(.8,Eigen::Vector3d::UnitZ())*
    Eigen::AngleAxisd(-.2,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(.15,Eigen::Vector3d::UnitX()));
  const auto level=mo::levelFrdFromFlu(q);
  mo::Projection map(config);
  for (const Eigen::Vector3d &p : std::vector<Eigen::Vector3d>{{2.,0.,0.},{0.,4.,0.},{-6.,0.,0.},{0.,-8.,0.}})
    map.add(mount.inverse()*(level.transpose()*p),mount,level);
  assert(map.distances[0]>=199 && map.distances[0]<=200);
  assert(map.distances[18]>=399 && map.distances[18]<=400);  // right: clockwise +90
  assert(map.distances[36]>=599 && map.distances[36]<=600);
  assert(map.distances[54]>=799 && map.distances[54]<=800);  // left: clockwise +270
  assert(map.distances[9]==mo::unknown);  // No fabricated free space between returns.
  const auto before=map.distances;
  for (const auto &p : std::vector<Eigen::Vector3d>{{1.,0.,1.},{1.,0.,-1.},{40.,0.,0.}})
    map.add(mount.inverse()*(level.transpose()*p),mount,level);
  map.add({NAN,1,1},mount,level); map.add({INFINITY,1,1},mount,level);
  assert(map.distances==before); // floor/ceiling/out of range/nonfinite cannot clear or obstruct horizontal bins.
  mo::Projection self(config);
  self.add(mount.inverse()*Eigen::Vector3d(.25,.1,.1),mount,level);
  assert(self.known()==0);
  // A real wall at 46 cm must not become an invented 28 cm wall after
  // applying free-ray translation margins. Keep the real measurement even when the clearance target changes.
  mo::Projection close_wall(config);
  close_wall.addRay(mount.inverse()*Eigen::Vector3d(.46,0.,0.),true,mount,
                    mo::levelFrdFromFlu(Eigen::Quaterniond::Identity()));
  close_wall.finishRays();
  assert(close_wall.distances[0]>=45 && close_wall.distances[0]<=46);
  // Real hit-only clouds: all returns give coverage, but off-slab endpoints
  // never become direct obstacles. Require five measured sub-bins to fill
  // an otherwise unknown output sector with a bounded path distance.
  const auto identity = Eigen::Isometry3d::Identity();
  const auto level_identity = Eigen::Matrix3d::Identity();
  mo::Projection overhead(config);
  for (int deg=0;deg<360;++deg) {
    const double a=deg*mo::pi/180.;
    overhead.addObservedReturn({10.*std::cos(a),10.*std::sin(a),1.},identity,level_identity);
  }
  assert(overhead.valid_return_points==360 && overhead.returnCoverage()==72);
  assert(overhead.known()==0 && overhead.accepted_points==0);
  overhead.finishRays();
  assert(overhead.known()==72 && overhead.path_filled_sectors==72);
  for(auto d:overhead.distances) assert(d>=447 && d<=450); // clipped to 0.45m below, minus 2cm
  mo::Projection sparse_hits(config);
  sparse_hits.addObservedReturn({10.,0.,1.},identity,level_identity);
  sparse_hits.finishRays();
  assert(sparse_hits.returnCoverage()==1 && sparse_hits.known()==0);
  mo::Projection close_hits(config);
  for(int deg=-2;deg<=2;++deg){
    const double a=deg*mo::pi/180.;
    close_hits.addObservedReturn({10.*std::cos(a),10.*std::sin(a),1.},identity,level_identity);
  }
  close_hits.addObservedReturn({.61,0.,0.},identity,level_identity);
  close_hits.finishRays();
  assert(close_hits.distances[0]>=60 && close_hits.distances[0]<=61);
  assert(close_hits.distances[36]==mo::unknown);
  mo::Projection near_floor(config);
  for(int deg=-2;deg<=2;++deg){
    const double a=deg*mo::pi/180.;
    near_floor.addObservedReturn({.6*std::cos(a),.6*std::sin(a),2.},identity,level_identity);
  }
  near_floor.finishRays();
  assert(near_floor.returnCoverage()==1 && near_floor.known()==0);
  mo::Projection invalid_returns(config);
  invalid_returns.addObservedReturn({NAN,0.,1.},identity,level_identity);
  invalid_returns.addObservedReturn({.3,0.,.1},identity,level_identity);
  invalid_returns.addObservedReturn({101.,0.,0.},identity,level_identity);
  invalid_returns.finishRays();
  assert(invalid_returns.returnCoverage()==0 && invalid_returns.known()==0);
  mo::Projection disabled_paths(config);
  for(int deg=-2;deg<=2;++deg){
    const double a=deg*mo::pi/180.;
    disabled_paths.addObservedReturn({10.*std::cos(a),10.*std::sin(a),1.},identity,level_identity,false);
  }
  disabled_paths.finishRays();
  assert(disabled_paths.returnCoverage()==1 && disabled_paths.known()==0);
  // An explicitly measured empty scan is different from an absent scan.
  mo::Projection open_space(config), distant_wall(config), missing_arc(config);
  for(int deg=0;deg<360;++deg) {
    const double a=deg*mo::pi/180.;
    const Eigen::Vector3d unit(std::cos(a),std::sin(a),0.);
    open_space.addRay(100.*unit,false,identity,level_identity);
    distant_wall.addObservedReturn(45.*unit,identity,level_identity);
    if(deg>=3 && deg<=357) missing_arc.addRay(100.*unit,false,identity,level_identity);
  }
  open_space.finishRays(); distant_wall.finishRays(); missing_arc.finishRays();
  assert(open_space.known()==72 && open_space.no_return_filled_sectors==72);
  assert(open_space.valid_no_return_rays==360 && open_space.valid_return_points==0);
  assert(distant_wall.known()==72 && distant_wall.no_return_filled_sectors==0);
  for(auto d:open_space.distances) assert(d>=2996 && d<=3000);
  for(auto d:distant_wall.distances) assert(d>=2996 && d<=3000);
  assert(missing_arc.distances[0]==mo::unknown);
  mo::Projection mixed(config);
  for(int deg=-2;deg<=2;++deg) {
    const double a=deg*mo::pi/180.;
    mixed.addRay({100.*std::cos(a),100.*std::sin(a),0.},false,identity,level_identity);
  }
  mixed.addRay({.55,0.,0.},true,identity,level_identity);
  mixed.finishRays();
  assert(mixed.distances[0]>=54 && mixed.distances[0]<=55);
  assert(mixed.no_return_filled_sectors==0 && mixed.distances[36]==mo::unknown);
  mo::Projection absent(config);
  absent.finishRays(); assert(absent.known()==0 && absent.no_return_filled_sectors==0);
  mo::DiagnosticConfig confined;
  assert(confined.clearance==.60 && confined.release_hysteresis==.02);
  mo::Distances room;room.fill(500);room[0]=61;room[36]=100;
  auto net=mo::probeDirection(room,0.,Eigen::Vector2d::Zero(),confined,.4);
  mo::RiskLatch confined_latch;
  assert(confined_latch.assess(net,0.,confined.release_hysteresis)=="CLEAR_WITHIN_OBSERVED_RANGE");
  room[0]=59;net=mo::probeDirection(room,0.,Eigen::Vector2d::Zero(),confined,.4);
  assert(confined_latch.assess(net,0.,confined.release_hysteresis)=="OBSTACLE_IN_REQUESTED_DIRECTION");
  net=mo::probeDirection(room,mo::pi,Eigen::Vector2d::Zero(),confined,.4);
  assert(confined_latch.assess(net,mo::pi,confined.release_hysteresis)=="CLEAR_WITHIN_OBSERVED_RANGE");
  mo::Projection corridor(config);
  const auto upright=mo::levelFrdFromFlu(Eigen::Quaterniond::Identity());
  // A 1.22m-wide room leaves 21cm outside the 0.40m envelope on each side.
  for(int sample=0;sample<720;++sample) {
    const double a=sample*mo::pi/360.;
    const double distance=std::min(10./std::max(std::abs(std::cos(a)),1e-9),
                                   .61/std::max(std::abs(std::sin(a)),1e-9));
    const Eigen::Vector3d body(distance*std::cos(a),distance*std::sin(a),0.);
    corridor.addRay(mount.inverse()*body,true,mount,upright);
  }
  corridor.finishRays();assert(corridor.known()==72);
  assert(corridor.distances[18]>=60 && corridor.distances[54]>=60);
  net=mo::probeDirection(corridor.distances,0.,Eigen::Vector2d::Zero(),confined,.4);
  confined_latch.reset();
  assert(confined_latch.assess(net,0.,confined.release_hysteresis)=="CLEAR_WITHIN_OBSERVED_RANGE");
  mo::Projection inflated(config); inflated.add(mount.inverse()*(level.transpose()*Eigen::Vector3d(1.,0.,0.)),mount,level);
  assert(inflated.distances[1]==mo::unknown && inflated.distances[71]==mo::unknown);
  const Eigen::Vector3d adjacent(6*std::cos(5*mo::pi/180),6*std::sin(5*mo::pi/180),0);
  inflated.add(mount.inverse()*(level.transpose()*adjacent),mount,level);
  assert(inflated.distances[1]>=99 && inflated.distances[1]<=100);
  assert(inflated.distances[71]==mo::unknown); // Inflation never manufactures observed space.
  auto radial_config=config; radial_config.angular_inflation=false;
  mo::Projection radial(radial_config);
  radial.add({1.,0.,0.},identity,level_identity);
  radial.add(adjacent,identity,level_identity);
  radial.finishRays();
  assert(radial.distances[0]==100);
  assert(radial.distances[1]>=599 && radial.distances[1]<=600);
  assert(radial.distances[71]==mo::unknown);
  assert(mo::sector(0)==0 && mo::sector(mo::pi/2)==18 && mo::sector(-mo::pi/2)==54);
  bool rejected=false;try{auto bad=config;bad.range_max=700;mo::Projection ignored(bad);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);
  mo::DiagnosticConfig diagnostic;diagnostic.clearance=1.5;
  mo::Distances ranges;ranges.fill(mo::unknown);
  ranges[0]=500;ranges[1]=100;
  auto probe=mo::probeDirection(ranges,0.,Eigen::Vector2d::Zero(),diagnostic,.4);
  assert(probe.known==2 && probe.total>2 && probe.nearest==1.);
  mo::RiskLatch latch;
  assert(latch.assess(probe,0.,.2)=="OBSTACLE_IN_REQUESTED_DIRECTION"); // Adjacent obstacle beats an apparently clear centre ray.
  ranges[1]=500;probe=mo::probeDirection(ranges,0.,Eigen::Vector2d::Zero(),diagnostic,.4);
  assert(latch.assess(probe,0.,.2)=="UNKNOWN_DIRECTION"); // Missing coverage cannot become a green clearance.
  ranges.fill(500);ranges[0]=140;
  probe=mo::probeDirection(ranges,0.,Eigen::Vector2d::Zero(),diagnostic,.4);
  assert(latch.assess(probe,0.,.2)=="OBSTACLE_IN_REQUESTED_DIRECTION");
  ranges[0]=160;probe=mo::probeDirection(ranges,0.,Eigen::Vector2d::Zero(),diagnostic,.4);
  assert(latch.assess(probe,0.,.2)=="OBSTACLE_IN_REQUESTED_DIRECTION");
  assert(latch.assess(probe,-.001,.2)=="OBSTACLE_IN_REQUESTED_DIRECTION");
  assert(latch.assess(probe,.001,.2)=="OBSTACLE_IN_REQUESTED_DIRECTION"); // No flicker across 0/360 with tiny roll-stick jitter.
  ranges[0]=180;probe=mo::probeDirection(ranges,0.,Eigen::Vector2d::Zero(),diagnostic,.4);
  assert(latch.assess(probe,0.,.2)=="CLEAR_WITHIN_OBSERVED_RANGE");
  probe=mo::probeDirection(ranges,0.,Eigen::Vector2d(2.,0.),diagnostic,.4);
  assert(probe.stopping>3.2 && probe.stopping<3.4); // Current motion remains relevant even with a neutral stick.
  diagnostic.clearance=.3;
  probe=mo::probeDirection(ranges,0.,Eigen::Vector2d::Zero(),diagnostic,.4);
  assert(probe.stopping==.4);
  mo::DiagnosticConfig anticipation;
  ranges.fill(500);ranges[0]=250;
  const auto stationary=mo::probeDirection(ranges,0.,Eigen::Vector2d::Zero(),anticipation,.4);
  const auto warning=mo::earlyWarning(stationary,1.5,anticipation,.4);
  assert(warning.active&&warning.state=="EARLY_WARNING"&&std::abs(warning.distance-2.85)<1e-9);
  assert(stationary.stopping==.6); // Intent warns early without fabricating actual motion.
  const auto legacy=mo::probeDirection(ranges,0.,Eigen::Vector2d(1.5,0.),anticipation,.4);
  anticipation.preview=.6;
  const auto predictive=mo::probeDirection(ranges,0.,Eigen::Vector2d(1.5,0.),anticipation,.4);
  assert(std::abs(predictive.stopping-legacy.stopping-.9)<1e-9);
  assert(mo::earlyWarning(predictive,1.5,anticipation,.4).state=="BRAKING_ENVELOPE");
  const auto escape=mo::probeDirection(ranges,mo::pi,Eigen::Vector2d::Zero(),anticipation,.4);
  assert(!mo::earlyWarning(escape,1.5,anticipation,.4).active);
  ranges.fill(mo::unknown);ranges[0]=500;
  const auto incomplete=mo::probeDirection(ranges,0.,Eigen::Vector2d::Zero(),anticipation,.4);
  assert(mo::earlyWarning(incomplete,1.5,anticipation,.4).state=="UNKNOWN_DIRECTION");
  rejected=false;try{anticipation.preview=2.1;anticipation.validate();}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);
  rejected=false;try{mo::levelFrdFromFlu(Eigen::Quaterniond(0,0,0,0));}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);
  std::cout<<"PASS sensor tilt, roll/pitch compensation, FRD sectors, footprint inflation, unknown space and invalid inputs\n";
}
