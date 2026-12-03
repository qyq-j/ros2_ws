#include "hypothesis_selection.hpp"
#include <iostream>
#include <stdexcept>
using namespace btc_adapter;
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
Refinement valid(float x,double overlap=.9,double mse=.01){Refinement r;r.passed=true;r.converged=true;r.pose(0,3)=x;r.overlap=overlap;r.mse=mse;return r;}
Selection choose(const std::vector<Refinement>& r){return select(r,.05,.02,1.,.26);}
int main(){
  check(choose({}).best==-1,"empty candidates");
  check(choose({Refinement{}}).best==-1,"no accepted candidate");
  check(choose({Refinement{},valid(0)}).best==1,"fallback to second candidate");
  auto duplicate=choose({valid(0),valid(.1)});check(duplicate.best==0&&duplicate.competitor==-1,"same pose is not ambiguity");
  auto ambiguous=choose({valid(0),valid(10,.88,.02)});check(ambiguous.competitor==1,"distinct competitive pose must be ambiguous");
  auto weaker=choose({valid(0),valid(10,.7,.01)});check(weaker.best==0&&weaker.competitor==-1,"weak distinct pose");
  auto rotated=valid(0);rotated.pose.block<3,3>(0,0)=Eigen::AngleAxisf(.5,Eigen::Vector3f::UnitZ()).toRotationMatrix();
  check(choose({valid(0),rotated}).competitor==1,"different orientation must be ambiguous");
  std::cout<<"PASS: fallback, duplicate clustering, translation/orientation ambiguity, weaker candidate, empty/rejected inputs\n";
}
