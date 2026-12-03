#pragma once
#include <Eigen/Dense>
#include <vector>
#include <stdexcept>
inline std::vector<size_t> diverse_regions(const std::vector<Eigen::Vector3f>& positions,
 const std::vector<double>& scores,int count,float separation,double guard){
 if(count<1||separation<=0)throw std::invalid_argument("invalid region policy");
 std::vector<size_t> selected;
 for(size_t i=0;i<positions.size();++i){
  if(scores[i]>guard)continue;
  bool duplicate=false;for(auto j:selected)if((positions[i]-positions[j]).norm()<separation){duplicate=true;break;}
  if(!duplicate)selected.push_back(i);
  if(selected.size()>=size_t(count))break;
 }
 return selected;
}
inline std::vector<Eigen::Matrix4f> nearby_seeds(const Eigen::Matrix4f& center,float step){
 if(step<=0)throw std::invalid_argument("step must be positive");
 std::vector<Eigen::Matrix4f> seeds{center};
 for(int axis=0;axis<3;++axis)for(float sign:{-1.f,1.f}){auto t=center;t(axis,3)+=sign*(axis==2?.5f:1.f)*step;seeds.push_back(t);}
 for(float sign:{-1.f,1.f}){auto t=center;t.block<3,3>(0,0)=Eigen::AngleAxisf(sign*.104719755f,Eigen::Vector3f::UnitZ()).toRotationMatrix()*center.block<3,3>(0,0);seeds.push_back(t);}
 return seeds;
}
