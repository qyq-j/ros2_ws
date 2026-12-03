#include "geometric_seeds.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <map>
#include <queue>
#include <tuple>
namespace btc_adapter {
namespace {
constexpr double pi=3.14159265358979323846;
int direction(const Eigen::Vector3d &n){
  if(std::abs(n.z())>.866)return 16;
  if(std::abs(n.z())>.5)return -1;
  double angle=std::atan2(n.y(),n.x());while(angle<0)angle+=pi;while(angle>=pi)angle-=pi;
  return std::min(15,int(angle/pi*16));
}
using Heights=std::map<int,std::pair<double,size_t>>;
void height(Heights &bins,double z){auto &v=bins[int(std::floor(z))];v.first+=z;++v.second;}
std::vector<double> modes(const Heights &bins,size_t limit){
  std::vector<std::pair<size_t,double>> sorted;
  for(const auto &entry:bins)sorted.push_back({entry.second.second,entry.second.first/entry.second.second});
  std::sort(sorted.begin(),sorted.end(),[](const auto&a,const auto&b){return a.first!=b.first?a.first>b.first:a.second<b.second;});
  std::vector<double> out;for(const auto &v:sorted){out.push_back(v.second);if(out.size()==limit)break;}return out;
}
}
size_t GeometricSeeds::index(int x,int y,int z,int d)const{return ((size_t(z)*dims_.y()+y)*dims_.x()+x)*17+d;}
GeometricSeeds::GeometricSeeds(const Planes::ConstPtr &map){
  if(!map||map->empty())return;
  Eigen::Vector3d low=Eigen::Vector3d::Constant(1e9),high=-low;Heights floors;
  for(const auto &p:*map){const Eigen::Vector3d v(p.x,p.y,p.z),n(p.normal_x,p.normal_y,p.normal_z);
    if(!v.allFinite()||!n.allFinite()||n.norm()<.5)continue;low=low.cwiseMin(v);high=high.cwiseMax(v);
    if(direction(n.normalized())==16)height(floors,p.z);
  }
  if(!low.allFinite()||(high-low).minCoeff()<0)return;
  origin_=low.array().floor().matrix()-Eigen::Vector3d::Constant(3);
  if((high-origin_).maxCoeff()>4096)return;
  dims_=(high-origin_+Eigen::Vector3d::Constant(4)).array().ceil().cast<int>();
  const int64_t cells=int64_t(dims_.x())*dims_.y()*dims_.z();
  if((dims_.array()<=0).any()||cells<=0||cells>4000000){dims_.setZero();return;}
  grid_.resize(size_t(cells)*17);horizontal_heights_=modes(floors,6);
  for(const auto &p:*map){Eigen::Vector3d n(p.normal_x,p.normal_y,p.normal_z);
    if(!n.allFinite()||n.norm()<.5)continue;const int bin=direction(n.normalized());if(bin<0)continue;
    const Eigen::Vector3d v(p.x,p.y,p.z);if(!v.allFinite())continue;
    const Eigen::Vector3i cell=(v-origin_).array().floor().cast<int>();
    for(int dz=-2;dz<=2;++dz)for(int dy=-2;dy<=2;++dy)for(int dx=-2;dx<=2;++dx){
      const double distance=std::sqrt(double(dx*dx+dy*dy+dz*dz));if(distance>2.5)continue;
      const int x=cell.x()+dx,y=cell.y()+dy,z=cell.z()+dz;
      if(x<0||y<0||z<0||x>=dims_.x()||y>=dims_.y()||z>=dims_.z())continue;
      const int value=std::max(0,int(255-80*distance));
      for(int db=bin==16?0:-1;db<=(bin==16?0:1);++db){const int b=bin==16?16:(bin+db+16)%16;
        auto &score=grid_[index(x,y,z,b)];score=std::max<int>(score,db?value*.85:value);}
    }
  }
}
std::vector<Eigen::Matrix4d> GeometricSeeds::propose(const Planes::ConstPtr &query,
    const Eigen::Matrix3d &rotation,size_t limit)const{
  std::vector<Eigen::Matrix4d> out;if(grid_.empty()||!query||!rotation.allFinite())return out;
  std::array<std::vector<Eigen::Vector3d>,17> groups;Heights floors;Eigen::Matrix3d info=Eigen::Matrix3d::Zero();
  for(const auto &p:*query){Eigen::Vector3d n(p.normal_x,p.normal_y,p.normal_z),v(p.x,p.y,p.z);
    if(!n.allFinite()||n.norm()<.5||!v.allFinite())continue;n=rotation*n.normalized();v=rotation*v;
    const int bin=direction(n);if(bin<0)continue;groups[bin].push_back(v);info+=n*n.transpose();if(bin==16)height(floors,v.z());
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(info);
  if(eigen.info()!=Eigen::Success||eigen.eigenvalues().minCoeff()<.005*eigen.eigenvalues().maxCoeff())return out;
  struct Sample{Eigen::Vector3d point;int bin;double weight;};std::vector<Sample> samples;double weight=0;
  for(int bin=0;bin<17;++bin){auto &g=groups[bin];if(g.size()<8)continue;
    std::sort(g.begin(),g.end(),[](const auto&a,const auto&b){if(a.x()!=b.x())return a.x()<b.x();if(a.y()!=b.y())return a.y()<b.y();return a.z()<b.z();});
    const size_t count=std::min(size_t(8),g.size());const double w=(bin==16?1.:2.)/count;
    for(size_t i=0;i<count;++i){samples.push_back({g[i*g.size()/count],bin,w});weight+=w;}
  }
  if(samples.size()<16||weight<=0)return out;
  std::vector<double> heights;
  for(double a:horizontal_heights_)for(double b:modes(floors,3)){
    const double z=a-b;if(z<origin_.z()-2||z>origin_.z()+dims_.z()+2)continue;
    if(std::none_of(heights.begin(),heights.end(),[&](double old){return std::abs(old-z)<.75;}))heights.push_back(z);
  }
  if(heights.empty())return out;
  struct Seed{double score,x,y,z,yaw;};
  auto less=[](const Seed&a,const Seed&b){return a.score>b.score;};
  std::priority_queue<Seed,std::vector<Seed>,decltype(less)> best(less);
  struct Offset{int x,y,z,bin;double weight;};std::vector<Offset> offsets;samples.shrink_to_fit();
  for(int angle=0;angle<36;++angle){const double yaw=angle*pi/18,c=std::cos(yaw),s=std::sin(yaw);
    for(double z:heights){offsets.clear();
      for(const auto &p:samples){const double x=c*p.point.x()-s*p.point.y(),y=s*p.point.x()+c*p.point.y();
        offsets.push_back({int(std::floor(x)),int(std::floor(y)),int(std::floor(p.point.z()+z-origin_.z())),
          p.bin==16?16:(p.bin+int(std::lround(yaw/pi*16)))%16,p.weight});}
      for(int y=0;y<dims_.y();y+=3)for(int x=0;x<dims_.x();x+=3){double score=0;
        for(const auto &p:offsets){const int qx=x+p.x,qy=y+p.y;
          if(qx>=0&&qy>=0&&p.z>=0&&qx<dims_.x()&&qy<dims_.y()&&p.z<dims_.z())score+=p.weight*grid_[index(qx,qy,p.z,p.bin)];}
        score/=255*weight;if(score<.25)continue;
        if(best.size()<512||score>best.top().score){best.push({score,origin_.x()+x,origin_.y()+y,z,yaw});if(best.size()>512)best.pop();}
      }
    }
  }
  std::vector<Seed> sorted;while(!best.empty()){sorted.push_back(best.top());best.pop();}
  std::sort(sorted.begin(),sorted.end(),[](const Seed&a,const Seed&b){if(a.score!=b.score)return a.score>b.score;return std::tie(a.x,a.y,a.z,a.yaw)<std::tie(b.x,b.y,b.z,b.yaw);});
  std::vector<Seed> selected;
  for(const auto &s:sorted){bool duplicate=false;for(const auto &p:selected){const double angle=std::abs(std::remainder(s.yaw-p.yaw,2*pi));
      if(std::hypot(s.x-p.x,s.y-p.y)<4.5&&std::abs(s.z-p.z)<1.5&&angle<pi/9){duplicate=true;break;}}
    if(duplicate)continue;selected.push_back(s);Eigen::Matrix4d pose=Eigen::Matrix4d::Identity();
    pose.topLeftCorner<3,3>()=Eigen::AngleAxisd(s.yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix()*rotation;
    pose.topRightCorner<3,1>()=Eigen::Vector3d(s.x,s.y,s.z);out.push_back(pose);if(out.size()==limit)break;
  }
  return out;
}
}
