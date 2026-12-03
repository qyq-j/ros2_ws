#include <px4_slam_cpp/offline_refinement.hpp>
#include <pcl/common/transforms.h>
#include <cassert>
#include <iostream>

using namespace inspection_scene;
int main() {
    auto room=Cloud::Ptr(new Cloud);
    for(int i=-14;i<=14;++i)for(int j=-10;j<=10;++j) {
        room->emplace_back(5,i*.25f,2+j*.25f);
        room->emplace_back(-4,i*.25f,2+j*.25f);
        room->emplace_back(i*.25f,5,2+j*.25f);
        room->emplace_back(i*.25f,-4,2+j*.25f);
        room->emplace_back(i*.25f,j*.25f,0);
    }
    std::vector<RefinementFrame> frames;
    for(size_t i=0;i<10;++i) {
        RefinementFrame f;f.id=i;f.stamp=10+i*2;
        Pose truth=Pose::Identity();truth.translation()<<.1*i,.05*i,1.5;
        truth.linear()=(Eigen::AngleAxisd(.07,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(-.04,Eigen::Vector3d::UnitX())).toRotationMatrix();
        pcl::transformPointCloud(*room,*f.body,truth.inverse().matrix().cast<float>());
        f.initial=truth;
        const double bias=i?.22*std::sin(double(i)):0.;
        f.initial.translation()+=Eigen::Vector3d(bias,-bias*.7,bias*.4);
        f.initial.linear()=Eigen::AngleAxisd(i?.018*std::sin(double(i)):0.,Eigen::Vector3d::UnitZ()).toRotationMatrix()*truth.linear();
        f.pose=f.initial;frames.push_back(f);
    }
    const auto gauge=frames.front().pose;
    auto report=refineKeyframes(frames);
    const double before=report["before"]["surface_rms_m"],after=report["after"]["surface_rms_m"];
    std::cout<<"ROOM before="<<before<<" after="<<after<<"\nVALIDATION "<<report["held_out_before"]<<" -> "<<report["candidate_held_out"]<<" rejected="<<report["rejected_by_held_out_validation"]<<std::endl;
    assert(after<before*.75&&report["changed_keyframes"].get<size_t>()>=7);
    assert(frames.front().pose.matrix().isApprox(gauge.matrix(),1e-12));
    for(const auto &f:frames) {
        assert(f.pose.linear().row(2).isApprox(f.initial.linear().row(2),1e-12));
        assert((f.pose.translation()-f.initial.translation()).norm()<=.75);
        assert(std::abs(Eigen::AngleAxisd(f.pose.linear()*f.initial.linear().transpose()).angle())<=.05236);
    }
    std::cout<<"PASS independent keyframe surfaces reduce injected translation/yaw ghosting; fixed gauge, gravity and bounds preserved\n";
    // The same repeated planar lattice with a different overlap graph can
    // reach a local optimum that hurts distant revisits. A lower training
    // score must NOT authorize exporting those changed poses.
    for(size_t i=0;i<frames.size();++i){frames[i].pose=frames[i].initial;frames[i].stamp=10+i*5;}
    report=refineKeyframes(frames);
    assert(report["held_out_available"]&&report["rejected_by_held_out_validation"]);
    assert(report["candidate_held_out"]["surface_rms_m"].get<double>()>report["held_out_before"]["surface_rms_m"].get<double>()*1.05);
    for(const auto &f:frames)assert(f.pose.matrix().isApprox(f.initial.matrix(),1e-12));
    std::cout<<"PASS a local fit that worsens independent temporal overlaps restores every original pose\n";
    auto wall=Cloud::Ptr(new Cloud);
    for(int i=-20;i<=20;++i)for(int j=-10;j<=10;++j)wall->emplace_back(5,i*.2f,j*.2f);
    frames.clear();
    for(size_t i=0;i<3;++i){RefinementFrame f;f.id=i;f.stamp=10+2*i;f.body=wall;f.initial.translation()<<0,i*.3,i*.2;f.pose=f.initial;frames.push_back(f);}
    refineKeyframes(frames);
    for(const auto &f:frames)assert(std::abs(f.pose.translation().y()-f.initial.translation().y())<1e-5&&std::abs(f.pose.translation().z()-f.initial.translation().z())<1e-5);
    std::cout<<"PASS an ambiguous flat wall does not invent along-wall or vertical corrections\n";
    frames[1].initial.translation().x()=100;frames[1].pose=frames[1].initial;
    frames.resize(2);report=refineKeyframes(frames);
    assert(report["changed_keyframes"]==0&&report["before"]["matched"]==0);
    std::cout<<"PASS disjoint regions are preserved without fabricated registration or deleting unmatched geometry\n";
}
