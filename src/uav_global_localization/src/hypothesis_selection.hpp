#pragma once
#include "icp_refine.hpp"
#include <vector>
#include <algorithm>
namespace btc_adapter {
struct Selection {int best=-1,competitor=-1;};
inline Selection select(const std::vector<Refinement>& results,double overlap_margin,double mse_margin,
                        double translation_tolerance,double angle_tolerance) {
  std::vector<int> valid;
  for(size_t i=0;i<results.size();++i)if(results[i].passed)valid.push_back(i);
  std::stable_sort(valid.begin(),valid.end(),[&](int a,int b){
    if(std::abs(results[a].overlap-results[b].overlap)>1e-9)return results[a].overlap>results[b].overlap;
    return results[a].mse<results[b].mse;
  });
  Selection s;if(valid.empty())return s;s.best=valid.front();
  const auto &best=results[s.best];
  for(int i:valid)if(i!=s.best){
    const auto &other=results[i];
    double distance=(best.pose.block<3,1>(0,3)-other.pose.block<3,1>(0,3)).norm();
    double angle=Eigen::Quaternionf(best.pose.block<3,3>(0,0)).angularDistance(Eigen::Quaternionf(other.pose.block<3,3>(0,0)));
    if((distance>translation_tolerance||angle>angle_tolerance)&&
        other.overlap>=best.overlap-overlap_margin&&other.mse<=best.mse+mse_margin){s.competitor=i;break;}
  }
  return s;
}
}
