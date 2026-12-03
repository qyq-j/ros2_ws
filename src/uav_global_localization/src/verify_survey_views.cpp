#include "icp_refine.hpp"
#include "hypothesis_selection.hpp"
#include "reference_io.hpp"
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>
#include <Eigen/Eigenvalues>
#include <iostream>

using Json=nlohmann::json;
using Mat=Eigen::Matrix4d;
using namespace btc_adapter;
namespace fs=std::filesystem;
Cloud::Ptr load(const fs::path &path) {
  auto cloud=std::make_shared<Cloud>();pcl::PointCloud<pcl::PointXYZ> input;
  if(pcl::io::loadPCDFile(path.string(),input)<0||input.size()<300)throw std::runtime_error("Missing or sparse survey cloud");
  for(const auto &p:input){if(!p.getVector3fMap().allFinite())throw std::runtime_error("Nonfinite survey reference");
    pcl::PointXYZI q;q.x=p.x;q.y=p.y;q.z=p.z;q.intensity=0;cloud->push_back(q);}
  return cloud;
}
Cloud::Ptr voxel(Cloud::Ptr input,float size) {
  auto result=std::make_shared<Cloud>();pcl::VoxelGrid<pcl::PointXYZI> grid;
  grid.setInputCloud(input);grid.setLeafSize(size,size,size);grid.filter(*result);return result;
}
Json matrix(const Mat &pose){Json value=Json::array();for(int r=0;r<4;++r){Json row=Json::array();for(int c=0;c<4;++c)row.push_back(pose(r,c));value.push_back(row);}return value;}
double yaw(const Eigen::Matrix3d &r){return std::atan2(r(1,0),r(0,0));}
// This tool constructs immutable references OFFLINE. Stored survey poses are
// bounded priors for reference alignment, never initial guesses at runtime.
Refinement evaluate(Cloud::Ptr source,TargetTree::Ptr tree,const Mat &pose) {
  Refinement r;r.pose=pose.cast<float>();pcl::transformPointCloud(*source,*r.aligned,r.pose);
  size_t hits=0,count=0;double error=0;std::vector<int> ids(1);std::vector<float> distances(1);
  for(const auto &p:*r.aligned)if(tree->nearestKSearch(p,1,ids,distances)>0){
    if(distances[0]<.09f)++hits;
    if(distances[0]<=.75f*.75f){error+=distances[0];++count;}
  }
  r.overlap=double(hits)/source->size();r.mse=count?error/count:1e9;
  r.converged=pose.allFinite();r.passed=r.converged&&r.overlap>=.65&&r.mse<=.10;return r;
}
int main(int argc,char **argv) {
  try {
    if(argc!=4)throw std::runtime_error("usage: btc_verify_survey_views requests.json reference_manifest.json output_directory");
    const fs::path request_path=argv[1],manifest_path=argv[2],output=argv[3];
    Json request,manifest;{std::ifstream f(request_path);f>>request;}{std::ifstream f(manifest_path);f>>manifest;}
    if(request.at("map_id")!=manifest.at("map_id")||request.at("map_digest")!=manifest.at("map_digest")||
       request.at("map_sha256")!=manifest.at("map_sha256")||request.at("views").size()>64)
      throw std::runtime_error("Survey requests do not match the saved map");
    const auto map_path=inside(manifest_path.parent_path(),manifest.at("reference_map_file"));
    if(sha256(map_path)!=manifest.at("map_sha256").get<std::string>())throw std::runtime_error("Saved map changed");
    auto target=voxel(load(map_path),.2f),coarse_target=voxel(target,.5f);
    auto tree=std::make_shared<TargetTree>();tree->setInputCloud(target);
    auto coarse_tree=std::make_shared<TargetTree>();coarse_tree->setInputCloud(coarse_target);
    fs::create_directories(output);
    Json bank={{"schema",1},{"map_id",manifest.at("map_id")},{"map_digest",manifest.at("map_digest")},
      {"map_sha256",manifest.at("map_sha256")},{"recipe",request.at("recipe")},{"source",request.at("source")},
      {"views",Json::array()},{"rejected",Json::array()}};
    Mat previous=Mat::Identity();int64_t previous_end=0;
    for(const auto &view:request.at("views")){
      const auto first=view.at("first_stamp_ns").get<int64_t>(),last=view.at("source_stamp_ns").get<int64_t>();
      if(first<=0||last<first||first<=previous_end)throw std::runtime_error("Survey windows overlap or have invalid sample times");
      previous_end=last;
      const Mat initial=rigid(view.at("pose")),record_sensor=rigid(view.at("record_from_sensor"));
      auto source=voxel(load(view.at("file").get<std::string>()),.2f),coarse_source=voxel(source,.5f);
      // Require spatial geometry, not only an infinite ground plane.
      Eigen::Vector3d mean=Eigen::Vector3d::Zero();for(const auto &p:*source)mean+=p.getVector3fMap().cast<double>();mean/=source->size();
      Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();for(const auto &p:*source){const Eigen::Vector3d d=p.getVector3fMap().cast<double>()-mean;covariance+=d*d.transpose();}
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance/source->size());
      if(eig.info()!=Eigen::Success||eig.eigenvalues()(0)/std::max(1e-9,eig.eigenvalues()(2))<.001){
        bank["rejected"].push_back({{"stamp_ns",last},{"reason","DEGENERATE_GEOMETRY"}});continue;
      }
      std::vector<Refinement> results;
      for(double angle:{0.,-.1745329252,.1745329252,-.3490658504,.3490658504}){
        Mat guess=initial;guess.block<3,3>(0,0)=Eigen::AngleAxisd(angle,Eigen::Vector3d::UnitZ()).toRotationMatrix()*initial.block<3,3>(0,0);
        pcl::IterativeClosestPoint<pcl::PointXYZI,pcl::PointXYZI> icp;
        icp.setInputSource(coarse_source);icp.setInputTarget(coarse_target);icp.setSearchMethodTarget(coarse_tree,true);
        icp.setMaxCorrespondenceDistance(2.);icp.setMaximumIterations(25);Cloud aligned;icp.align(aligned,guess.cast<float>());
        if(!icp.hasConverged())continue;
        auto fit=refine(source,target,icp.getFinalTransformation(),.10,.65,tree);
        if(!fit.converged)continue;
        Mat pose=fit.pose.cast<double>();const Eigen::Matrix3d delta=pose.block<3,3>(0,0)*initial.block<3,3>(0,0).transpose();
        const double correction_yaw=yaw(delta);
        if((pose.block<3,1>(0,3)-initial.block<3,1>(0,3)).norm()>.75||std::abs(correction_yaw)>.4||
           (delta*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ()).norm()>.05236)continue;
        pose.block<3,3>(0,0)=Eigen::AngleAxisd(correction_yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix()*initial.block<3,3>(0,0);
        results.push_back(evaluate(source,tree,pose));
      }
      const auto selection=select(results,.05,.02,.5,.15);
      if(selection.best<0||selection.competitor>=0){bank["rejected"].push_back({{"stamp_ns",last},{"reason",selection.best<0?"QUALITY_REJECTED":"AMBIGUOUS"}});continue;}
      const auto &best=results.at(selection.best);const Mat pose=best.pose.cast<double>(),offset=pose*record_sensor.inverse();
      if(!bank["views"].empty()&&((offset.block<3,1>(0,3)-previous.block<3,1>(0,3)).norm()>.5||
         Eigen::Quaterniond(offset.block<3,3>(0,0)).angularDistance(Eigen::Quaterniond(previous.block<3,3>(0,0)))>.15)){
        bank["rejected"].push_back({{"stamp_ns",last},{"reason","INCONSISTENT_REFERENCE_WINDOW"}});continue;
      }
      previous=offset;const auto name="view_"+std::to_string(bank["views"].size())+".pcd";
      pcl::io::savePCDFileBinary((output/name).string(),*source);
      bank["views"].push_back({{"file",name},{"sha256",sha256(output/name)},{"pose",matrix(pose)},
        {"source_stamp_ns",last},{"first_stamp_ns",first},{"overlap",best.overlap},{"mse",best.mse}});
      std::cout<<"VERIFIED_VIEW stamp="<<last<<" overlap="<<best.overlap<<" mse="<<best.mse<<std::endl;
    }
    std::ofstream(output/"views.json")<<bank.dump(2)<<'\n';
    if(bank["views"].size()<3)throw std::runtime_error("Need at least three independent verified ground windows; inspect rejected views");
    std::cout<<"VERIFIED_SURVEY_VIEWS "<<bank["views"].size()<<std::endl;
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<std::endl;return 1;}
}
