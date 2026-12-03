#include <px4_slam_cpp/offline_refinement.hpp>
#include <pcl/features/normal_3d.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/io/pcd_io.h>
#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <map>
#include <numeric>
#include <sstream>

namespace inspection_scene {
namespace {
using NormalCloud=pcl::PointCloud<pcl::PointNormal>;
constexpr double radius=.8,robust=.08,prior=.01,max_translation=.75,max_yaw=.05235987756;
double huber(double r) {r=std::abs(r);return r<=robust?.5*r*r:robust*(r-.5*robust);}
Eigen::Vector4d offset(const RefinementFrame &f) {
    const Eigen::Matrix3d r=f.pose.linear()*f.initial.linear().transpose();
    Eigen::Vector4d d;d<<f.pose.translation()-f.initial.translation(),10*std::atan2(r(1,0),r(0,0));return d;
}
Pose updated(const Pose &pose,const Eigen::Vector4d &step,double fraction) {
    Pose out=pose;out.translation()+=fraction*step.head<3>();
    out.linear()=Eigen::AngleAxisd(fraction*step[3]/10.,Eigen::Vector3d::UnitZ()).toRotationMatrix()*pose.linear();
    return out;
}
struct Samples {NormalCloud::Ptr body{new NormalCloud};std::vector<size_t> neighbors;};
struct Target {NormalCloud::Ptr points{new NormalCloud};pcl::KdTreeFLANN<pcl::PointNormal> tree;};
struct Score {
    double loss=0,squared=0;size_t eligible=0,matched=0;
    Eigen::Matrix4d h=Eigen::Matrix4d::Zero();Eigen::Vector4d gradient=Eigen::Vector4d::Zero();
    double normalized()const{return eligible?loss/eligible:0;}
};
void targetFor(size_t id,const std::vector<RefinementFrame> &frames,const std::vector<Samples> &samples,Target &target) {
    // The source frame is NEVER in its own target. Otherwise a blurred map
    // can "verify" itself without aligning any independent observations.
    for(size_t neighbor:samples[id].neighbors) {
        const Pose &pose=frames[neighbor].pose;
        for(const auto &p:*samples[neighbor].body) {
            const Eigen::Vector3d q=pose*p.getVector3fMap().cast<double>();
            const Eigen::Vector3d n=pose.linear()*p.getNormalVector3fMap().cast<double>();
            pcl::PointNormal out;out.getVector3fMap()=q.cast<float>();out.getNormalVector3fMap()=n.cast<float>();target.points->push_back(out);
        }
    }
    if(!target.points->empty())target.tree.setInputCloud(target.points);
}
Score evaluate(const RefinementFrame &frame,const Samples &samples,const Target &target,bool derivatives=false) {
    Score score;if(target.points->size()<50)return score;
    std::vector<int> ids(5);std::vector<float> distances(5);
    for(const auto &p:*samples.body) {
        ++score.eligible;
        const Eigen::Vector3d point=frame.pose*p.getVector3fMap().cast<double>();
        const Eigen::Vector3d source_n=frame.pose.linear()*p.getNormalVector3fMap().cast<double>();
        pcl::PointNormal query;query.getVector3fMap()=point.cast<float>();
        const int found=target.tree.nearestKSearch(query,5,ids,distances);
        int match=-1;
        for(int i=0;i<found;++i)if(distances[i]<radius*radius&&
            std::abs(source_n.dot(target.points->at(ids[i]).getNormalVector3fMap().cast<double>()))>.94) {match=ids[i];break;}
        if(match<0){score.loss+=huber(radius);continue;}
        const auto &nearest=target.points->at(match);
        const Eigen::Vector3d n=nearest.getNormalVector3fMap().cast<double>();
        const double residual=n.dot(point-nearest.getVector3fMap().cast<double>());
        score.loss+=huber(residual);score.squared+=residual*residual;++score.matched;
        if(derivatives) {
            Eigen::Vector4d j;j<<n,(point-frame.pose.translation()).cross(n).z()/10.;
            const double weight=std::abs(residual)>robust?robust/std::abs(residual):1.;
            score.h+=weight*j*j.transpose();score.gradient+=weight*j*residual;
        }
    }
    return score;
}
struct Summary {double loss=0,squared=0;size_t matched=0,eligible=0,weak=0;};
Summary summary(const std::vector<RefinementFrame> &frames,const std::vector<Samples> &samples) {
    Summary all;
    for(size_t i=0;i<frames.size();++i) {
        Target target;targetFor(i,frames,samples,target);const auto score=evaluate(frames[i],samples[i],target);
        if(!score.eligible){++all.weak;continue;}
        all.loss+=score.normalized()+.5*prior*offset(frames[i]).squaredNorm();
        all.squared+=score.squared;all.matched+=score.matched;all.eligible+=score.eligible;
        if(score.matched<50||double(score.matched)/score.eligible<.25)++all.weak;
    }
    return all;
}
Json describe(const Summary &s) {
    return {{"objective",s.loss},{"surface_rms_m",s.matched?std::sqrt(s.squared/s.matched):0.},
        {"matched",s.matched},{"eligible",s.eligible},{"overlap",s.eligible?double(s.matched)/s.eligible:0.},
        {"weak_overlap_frames",s.weak}};
}
}

std::vector<RefinementFrame> readKeyframes(const std::filesystem::path &archive) {
    std::ifstream journal(archive/"poses.txt");if(!journal)throw std::runtime_error("Missing keyframe pose journal");
    std::map<size_t,RefinementFrame> indexed;std::string line;
    while(std::getline(journal,line)) {
        std::istringstream row(line);RefinementFrame f;double x,y,z,w,qx,qy,qz;std::string extra;
        if(!(row>>f.id>>f.stamp>>x>>y>>z>>w>>qx>>qy>>qz)||row>>extra||f.id>100000||!std::isfinite(f.stamp)||f.stamp<=0)
            throw std::runtime_error("Invalid keyframe pose journal row");
        Eigen::Quaterniond q(w,qx,qy,qz);f.initial.translation()<<x,y,z;
        if(!f.initial.translation().allFinite()||!q.coeffs().allFinite()||std::abs(q.norm()-1)>.01)
            throw std::runtime_error("Nonfinite or invalid keyframe pose");
        f.initial.linear()=q.normalized().toRotationMatrix();f.pose=f.initial;indexed[f.id]=f;
    }
    if(indexed.size()<2||indexed.size()>10000)throw std::runtime_error("Need 2..10000 archived keyframes");
    std::vector<RefinementFrame> frames;
    for(auto &[id,f]:indexed) {
        if(id!=frames.size()||(!frames.empty()&&f.stamp<=frames.back().stamp))throw std::runtime_error("Keyframe journal has missing IDs or unordered acquisition times");
        const auto file=archive/(std::to_string(id)+".pcd");
        if(!std::filesystem::is_regular_file(file)||std::filesystem::file_size(file)>2*1024*1024||
            pcl::io::loadPCDFile(file.string(),*f.body)<0||f.body->size()<50||f.body->size()>8000)
            throw std::runtime_error("Missing, oversized or invalid body keyframe: "+file.string());
        for(const auto &p:*f.body)if(!p.getVector3fMap().allFinite()||p.getVector3fMap().norm()>31)
            throw std::runtime_error("Invalid keyframe body coordinates");
        frames.push_back(std::move(f));
    }
    return frames;
}

Json refineKeyframes(std::vector<RefinementFrame> &frames,int sweeps) {
    if(frames.size()<2||sweeps<1||sweeps>20)throw std::invalid_argument("Invalid refinement input");
    std::vector<Samples> samples(frames.size());
    for(size_t i=0;i<frames.size();++i) {
        auto normals=pcl::make_shared<pcl::PointCloud<pcl::Normal>>();
        pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> estimator;estimator.setInputCloud(frames[i].body);estimator.setKSearch(15);estimator.compute(*normals);
        const size_t stride=std::max(size_t(1),(frames[i].body->size()+1499)/1500);
        for(size_t j=0;j<frames[i].body->size();j+=stride) {
            const auto &n=normals->at(j);Eigen::Vector3f normal(n.normal_x,n.normal_y,n.normal_z);
            if(!normal.allFinite()||normal.norm()<.5||!std::isfinite(n.curvature)||n.curvature>.04)continue;
            pcl::PointNormal p;p.getVector3fMap()=frames[i].body->at(j).getVector3fMap();p.getNormalVector3fMap()=normal.normalized();samples[i].body->push_back(p);
        }
        std::vector<std::pair<double,size_t>> nearby,temporal;
        for(size_t j=0;j<frames.size();++j)if(i!=j) {
            const double d=(frames[i].initial.translation()-frames[j].initial.translation()).norm(),dt=std::abs(frames[i].stamp-frames[j].stamp);
            if(d>35)continue;
            (dt<10?temporal:nearby).emplace_back(dt<10?dt:d,j);
        }
        std::sort(nearby.begin(),nearby.end());std::sort(temporal.begin(),temporal.end());
        for(auto *list:{&temporal,&nearby})for(size_t j=0;j<std::min(size_t(4),list->size());++j)samples[i].neighbors.push_back(list->at(j).second);
    }
    // Keep a separate set of more distant-in-time overlaps out of the fit.
    // A lower training residual alone does not establish better revisits.
    auto validation=samples;
    for(size_t i=0;i<frames.size();++i) {
        validation[i].neighbors.clear();std::vector<std::pair<double,size_t>> candidates;
        for(size_t j=0;j<frames.size();++j)if(i!=j&&std::abs(frames[i].stamp-frames[j].stamp)>=20&&
            std::find(samples[i].neighbors.begin(),samples[i].neighbors.end(),j)==samples[i].neighbors.end()) {
            const double distance=(frames[i].initial.translation()-frames[j].initial.translation()).norm();
            if(distance<35)candidates.emplace_back(distance,j);
        }
        std::sort(candidates.begin(),candidates.end());
        for(size_t j=0;j<std::min(size_t(4),candidates.size());++j)validation[i].neighbors.push_back(candidates[j].second);
    }
    const auto original=frames;
    const Summary before=summary(frames,samples),validation_before=summary(frames,validation);Summary previous=before;
    size_t accepted_sweeps=0;
    for(int sweep=0;sweep<sweeps;++sweep) {
        std::vector<Eigen::Vector4d> steps(frames.size(),Eigen::Vector4d::Zero());
        for(size_t i=1;i<frames.size();++i) { // Fix the first pose as the map gauge.
            Target target;targetFor(i,frames,samples,target);const auto score=evaluate(frames[i],samples[i],target,true);
            if(score.matched<50||score.eligible==0||double(score.matched)/score.eligible<.25)continue;
            const Eigen::Matrix4d h=score.h/score.eligible;
            const Eigen::Vector4d gradient=score.gradient/score.eligible+prior*offset(frames[i]);
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eigen(h);
            if(eigen.info()!=Eigen::Success||eigen.eigenvalues().maxCoeff()<1e-6)continue;
            // Fit only directions constrained by surfaces. A flat wall must
            // not invent along-wall or vertical motion to reduce its residual.
            Eigen::Vector4d step=Eigen::Vector4d::Zero();
            for(int axis=0;axis<4;++axis)if(eigen.eigenvalues()[axis]>.001*eigen.eigenvalues().maxCoeff()) {
                const auto direction=eigen.eigenvectors().col(axis);
                step-=direction*direction.dot(gradient)/(eigen.eigenvalues()[axis]+prior);
            }
            if(!step.allFinite())continue;
            if(step.head<3>().norm()>.15)step.head<3>()*=.15/step.head<3>().norm();
            step[3]=std::clamp(step[3],-.06,.06);
            for(double fraction:{1.,.5,.25}) {
                auto candidate=frames[i];candidate.pose=updated(frames[i].pose,step,fraction);
                const auto d=offset(candidate);
                if(d.head<3>().norm()>max_translation||std::abs(d[3]/10)>max_yaw)continue;
                const auto next=evaluate(candidate,samples[i],target);
                const double current_loss=score.normalized()+.5*prior*offset(frames[i]).squaredNorm();
                if(next.matched>=.98*score.matched&&next.normalized()+.5*prior*d.squaredNorm()<current_loss-1e-9) {steps[i]=fraction*step;break;}
            }
        }
        bool accepted=false;
        for(double fraction:{1.,.5,.25}) {
            auto proposed=frames;
            for(size_t i=1;i<frames.size();++i)proposed[i].pose=updated(frames[i].pose,steps[i],fraction);
            const auto next=summary(proposed,samples);
            // Recheck all independent overlaps after simultaneous updates;
            // local improvements alone can move two scans past each other.
            if(next.matched>=.98*previous.matched&&next.loss<previous.loss-1e-8) {
                frames=std::move(proposed);previous=next;accepted=true;++accepted_sweeps;break;
            }
        }
        std::cout<<"REFINEMENT_PROGRESS sweep="<<sweep+1<<" accepted="<<accepted<<" surface_rms_m="<<describe(previous)["surface_rms_m"]<<std::endl;
        if(!accepted)break;
    }
    auto validation_after=summary(frames,validation);
    const auto attempted_validation=validation_after;
    const bool validation_available=validation_before.matched>=2000;
    const bool validation_regressed=validation_available&&(
        validation_after.matched<.95*validation_before.matched||
        validation_after.loss>validation_before.loss*1.02||
        (validation_after.matched&&validation_after.squared/validation_after.matched>
            1.05*1.05*validation_before.squared/validation_before.matched));
    if(validation_regressed){frames=original;previous=before;validation_after=validation_before;}
    double maximum_translation=0,maximum_yaw=0;size_t changed=0;
    Json corrections=Json::array();
    for(const auto &f:frames) {
        const auto d=offset(f);maximum_translation=std::max(maximum_translation,d.head<3>().norm());maximum_yaw=std::max(maximum_yaw,std::abs(d[3]/10));
        if(d.norm()>1e-5)++changed;
        corrections.push_back({{"id",f.id},{"stamp",f.stamp},{"translation_m",d.head<3>().norm()},{"yaw_deg",d[3]*180./(10*M_PI)}});
    }
    return {{"schema",1},{"method","bounded_gravity_preserving_cross_keyframe_surfaces"},
        {"keyframes",frames.size()},{"accepted_sweeps",accepted_sweeps},{"changed_keyframes",changed},
        {"before",describe(before)},{"after",describe(previous)},
        {"held_out_before",describe(validation_before)},{"held_out_after",describe(validation_after)},
        {"candidate_held_out",describe(attempted_validation)},
        {"held_out_available",validation_available},{"rejected_by_held_out_validation",validation_regressed},
        {"max_translation_m",maximum_translation},{"max_yaw_deg",maximum_yaw*180/M_PI},
        {"translation_limit_m",max_translation},{"yaw_limit_deg",max_yaw*180/M_PI},
        {"first_pose_fixed",true},{"roll_pitch_preserved",true},{"source_modified",false},
        {"first_keyframe_stamp_s",frames.front().stamp},{"last_keyframe_stamp_s",frames.back().stamp},
        {"validated_against_scene_truth",false},{"corrections",corrections}};
}
}
