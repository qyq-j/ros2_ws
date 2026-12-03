#include "icp_refine.hpp"
#include "geometric_seeds.hpp"
#include <pcl/common/transforms.h>
#include <algorithm>
#include <iostream>
#include <stdexcept>
using namespace btc_adapter;
void check(bool value,const char *message){if(!value)throw std::runtime_error(message);}
int main(){
  auto map=std::make_shared<Cloud>();
  for(int i=-20;i<=20;++i)for(int j=-20;j<=20;++j){
    const float a=i*.3f,b=j*.3f;
    map->emplace_back(pcl::PointXYZI{a,b,0,0});
    map->emplace_back(pcl::PointXYZI{6,a,(b+6)*.5f,0});
    map->emplace_back(pcl::PointXYZI{a,6,(b+6)*.5f,0});
  }
  const Eigen::Matrix3d local=(Eigen::AngleAxisd(.6,Eigen::Vector3d::UnitZ())*
    Eigen::AngleAxisd(.122173048,Eigen::Vector3d::UnitY())).toRotationMatrix();
  Eigen::Matrix4f truth=Eigen::Matrix4f::Identity();
  truth.topLeftCorner<3,3>()=(Eigen::AngleAxisd(.4,Eigen::Vector3d::UnitZ()).toRotationMatrix()*local).cast<float>();
  truth.topRightCorner<3,1>()=Eigen::Vector3f(1.1f,-.7f,.3f);
  auto source=std::make_shared<Cloud>();pcl::transformPointCloud(*map,*source,truth.inverse());
  Eigen::Matrix4f guess=truth;
  guess.topLeftCorner<3,3>()=(Eigen::AngleAxisd(.43,Eigen::Vector3d::UnitZ())*
    Eigen::AngleAxisd(.08,Eigen::Vector3d::UnitX())).toRotationMatrix().cast<float>()*local.cast<float>();
  guess.topRightCorner<3,1>()+=Eigen::Vector3f(.06f,-.05f,.04f);
  const auto result=refineGravity(source,map,guess,local,.1,.65);
  check(result.passed&&result.overlap>.95&&result.mse<.01,"gravity-aware registration must recover a pitched sensor");
  const Eigen::Matrix3d navigation=result.pose.topLeftCorner<3,3>().cast<double>()*local.transpose();
  check((navigation*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ()).norm()<1e-5,"navigation gravity must not tilt");
  check((result.pose.topRightCorner<3,1>()-truth.topRightCorner<3,1>()).norm()<.03,"sensor pose must retain XYZ registration");
  std::reverse(source->begin(),source->end());const auto reversed=refineGravity(source,map,guess,local,.1,.65);
  check(reversed.passed&&(result.pose-reversed.pose).norm()<1e-4,"registration must preserve equivalent point geometry");
  check(!refineGravity(source,map,guess,Eigen::Matrix3d::Zero(),.1,.65).passed,"invalid gravity rotation must be rejected");
  auto planes=std::make_shared<GeometricSeeds::Planes>(),query_planes=std::make_shared<GeometricSeeds::Planes>();
  for(size_t i=0;i<map->size();++i){pcl::PointXYZINormal p;const auto &v=map->at(i);p.x=v.x;p.y=v.y;p.z=v.z;
    p.normal_x=i%3==1?1:0;p.normal_y=i%3==2?1:0;p.normal_z=i%3==0?1:0;planes->push_back(p);}
  const Eigen::Matrix4f inverse=truth.inverse();pcl::transformPointCloudWithNormals(*planes,*query_planes,inverse);
  GeometricSeeds seeder(planes);const auto seeds=seeder.propose(query_planes,local,20);
  check(!seeds.empty(),"observable floor and two walls must produce global geometry proposals");
  bool nearby=false;for(const auto &seed:seeds)if((seed.topRightCorner<3,1>()-truth.topRightCorner<3,1>().cast<double>()).norm()<3.&&
    Eigen::Quaterniond(seed.topLeftCorner<3,3>()).angularDistance(Eigen::Quaterniond(truth.topLeftCorner<3,3>().cast<double>()))<.3)nearby=true;
  check(nearby,"global geometry proposals must cover the actual pose without a position prior");
  auto floor=std::make_shared<GeometricSeeds::Planes>();for(const auto &p:*query_planes){auto v=p;v.normal_x=0;v.normal_y=0;v.normal_z=1;floor->push_back(v);}
  check(seeder.propose(floor,Eigen::Matrix3d::Identity()).empty(),"single-direction geometry cannot provide a global pose");
  std::cout<<"PASS pitched acquisition sensor, gravity-aligned navigation, XYZ recovery, point reversal and invalid gravity rejection\n";
}
