#include "candidate_policy.hpp"
#include <iostream>
int main(){
 std::vector<Eigen::Vector3f> p{{0,0,0},{2,0,0},{4,0,0},{20,0,0},{21,0,0},{40,0,0}};
 std::vector<double>s{.1,.11,.12,.2,.3,.6};
 auto ids=diverse_regions(p,s,3,8,.7);
 if(ids!=std::vector<size_t>{0,3,5})return 1;
 if(diverse_regions(p,s,3,8,.5)!=std::vector<size_t>{0,3})return 2;
 Eigen::Matrix4f T=Eigen::Matrix4f::Identity();T(0,3)=9;
 auto seeds=nearby_seeds(T,2);
 if(seeds.size()!=9||!seeds[0].isApprox(T))return 3;
 for(auto&t:seeds)if(std::abs(t.block<3,3>(0,0).determinant()-1)>1e-5)return 4;
 if(std::abs(seeds[1](0,3)-7)>1e-5||std::abs(seeds[2](0,3)-11)>1e-5)return 5;
 std::cout<<"PASS: duplicate regions suppressed, score guard applied, distinct areas retained, seeds bounded and rigid\n";
}
