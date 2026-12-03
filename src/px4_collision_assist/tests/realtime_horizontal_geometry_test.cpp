#include <px4_collision_assist/realtime_horizontal_geometry.hpp>
#include <cassert>
#include <iostream>
#include <vector>
namespace rt=px4_collision_assist::realtime;
int main() {
  const Eigen::Matrix3d tilt=(Eigen::AngleAxisd(.7,rt::Vec::UnitZ())*
    Eigen::AngleAxisd(.4,rt::Vec::UnitY())*Eigen::AngleAxisd(-.3,rt::Vec::UnitX())).toRotationMatrix();
  const auto level=rt::levelFrd(tilt,tilt*rt::Vec(0,0,-9.81));
  rt::Config cfg;cfg.inflation=.1;rt::Projection projection(cfg);
  for(const rt::Vec &p:std::vector<rt::Vec>{{.8,0,0},{0,1.2,0},{-1.8,0,0},{0,-2.4,0}})
    projection.add(rt::Vec::Zero(),level*(tilt*rt::Vec(p.x(),-p.y(),-p.z())),false);
  auto d=projection.finish();assert(d[0]>=79&&d[0]<=80);assert(d[18]>=119&&d[18]<=120);
  assert(d[36]>=179&&d[36]<=180);assert(d[54]>=239&&d[54]<=240);assert(d[9]==rt::unknown);
  rt::Projection vertical(cfg);
  vertical.add(rt::Vec::Zero(),rt::Vec(1,0,-2),true);vertical.add(rt::Vec::Zero(),rt::Vec(1,0,2),true);
  vertical.add(rt::Vec::Zero(),rt::Vec(NAN,0,0),true);assert(vertical.finish()[0]==rt::unknown);
  rt::Projection close(cfg);close.add(rt::Vec::Zero(),rt::Vec(.46,0,0),true);assert(close.finish()[0]==46);
  assert(close.finish()[1]==rt::unknown&&close.finish()[71]==rt::unknown);
  for(int k=3;k<=7;++k){double a=k*rt::pi/180;close.add(rt::Vec::Zero(),rt::Vec(8*std::cos(a),8*std::sin(a),0),true);}
  assert(close.finish()[1]==46&&close.finish()[71]==rt::unknown);
  rt::Projection full(cfg),gap(cfg),no_free(cfg);
  for(int k=-2;k<=2;++k) {
    const double a=k*rt::pi/180;const rt::Vec end(8*std::cos(a),8*std::sin(a),0);
    full.add(rt::Vec::Zero(),end,true);if(k!=2)gap.add(rt::Vec::Zero(),end,true);no_free.add(rt::Vec::Zero(),end,false);
  }
  assert(full.finish()[0]==301);assert(gap.finish()[0]==rt::unknown);assert(no_free.finish()[0]==rt::unknown);assert(full.finish()[18]==rt::unknown);
  full.add(rt::Vec::Zero(),rt::Vec(1,0,0),false);assert(full.finish()[0]==100);
  rt::Projection uncertain(cfg);
  for(int k=-2;k<=2;++k){double a=k*rt::pi/180;uncertain.add(rt::Vec::Zero(),rt::Vec(8*std::cos(a),8*std::sin(a),0),true,.15);}
  assert(uncertain.finish()[0]==rt::unknown);
  bool rejected=false;try{rt::levelFrd(Eigen::Matrix3d::Identity(),rt::Vec::Zero());}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
  std::cout<<"PASS tilted native world, horizontal FRD sectors, floor/roof rejection, observed free coverage, hit priority and motion uncertainty\n";
}
