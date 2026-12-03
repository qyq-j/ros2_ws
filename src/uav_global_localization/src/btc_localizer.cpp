#include "include/btc.h"
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>
#include "hypothesis_selection.hpp"
#include "reference_io.hpp"
#include "geometric_seeds.hpp"
#include <chrono>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <filesystem>
#include <deque>
#include <future>
#include <optional>
#include <nlohmann/json.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
using Cloud=pcl::PointCloud<pcl::PointXYZI>;
using PlaneCloud=pcl::PointCloud<pcl::PointXYZINormal>;
using Mat=Eigen::Matrix4d;
using Scan=sensor_msgs::msg::PointCloud2;
using Json=nlohmann::json;
struct Frame {Cloud::Ptr cloud; Mat pose;};
class Global : public rclcpp::Node {
  friend struct GlobalRegression;
  std::unique_ptr<BtcDescManager> manager;
  std::vector<Cloud::Ptr> database;
  Cloud::Ptr global_target;
  btc_adapter::TargetTree::Ptr target_tree;
  PlaneCloud::Ptr global_planes;
  bool use_full_reference;
  bool confirmation_tracking=true;
  bool geometric_seeding=true;
  std::unique_ptr<btc_adapter::GeometricSeeds> geometry;
  Cloud::Ptr coarse_target;
  btc_adapter::TargetTree::Ptr coarse_tree;
  std::deque<Frame> window;
  struct Pending {Scan::ConstSharedPtr scan;std::chrono::steady_clock::time_point receipt;};
  std::deque<Pending> pending;
  double tf_wait_timeout=.3;
  size_t tf_queue_size=16;
  uint64_t input_generation=0;
  bool input_active=false;
  bool debug_input=false;
  uint64_t received_contexts=0,received_scans=0;
  std::chrono::steady_clock::time_point last_input_diagnostic{};
  rclcpp::Subscription<Scan>::SharedPtr scan_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr context_sub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr candidate_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub;
  std::string map_dir,diagnostic_dir;
  double leaf, fitness_limit, overlap_limit;
  int64_t last_stamp=-1;
  double plane_threshold=0.2;
  int window_size, confirmations, good=0,top_k;
  double ambiguity_overlap_margin,ambiguity_mse_margin,hypothesis_translation,hypothesis_angle;
  uint64_t query_id=0;
  builtin_interfaces::msg::Time visual_stamp;
  std::string map_frame="inspection_map",local_frame="ego_map";
  Json manifest,context;
  std::chrono::steady_clock::time_point context_receipt;
  double max_query_age=60.;
  double query_max_range=32.;
  tf2_ros::Buffer tf;
  tf2_ros::TransformListener listener;
  rclcpp::TimerBase::SharedPtr worker_timer;
  struct Outcome {bool ok=false;Mat global=Mat::Identity(),local=Mat::Identity();Json context;int64_t stamp=0;uint64_t generation=0;};
  std::future<Outcome> job;
  double last_overlap=0,last_mse=1e9;
  Mat previous=Mat::Identity();
  rclcpp::Publisher<Scan>::SharedPtr reference_pub,query_pub,target_pub,initial_pub,aligned_pub;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr label_pub;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> display_frames;
  rclcpp::TimerBase::SharedPtr reference_timer;
  Scan reference_message;
  std::string rejection="BTC retrieval rejected";
  std::string last_input_reset="STARTUP";
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr triangle_pub,links_pub;
  void show(Cloud::ConstPtr cloud,rclcpp::Publisher<Scan>::SharedPtr pub,const std::string& frame="") {
    Scan msg;pcl::toROSMsg(*cloud,msg);msg.header.frame_id=frame.empty()?map_frame:frame;msg.header.stamp=visual_stamp;pub->publish(msg);
  }
  void status(const std::string& s) {
    std_msgs::msg::String m;m.data=s+" [query="+std::to_string(query_id)+"]";status_pub->publish(m);RCLCPP_INFO(get_logger(),"%s",m.data.c_str());
    visualization_msgs::msg::Marker text;text.header.frame_id=map_frame;text.ns="btc_state";text.id=0;
    text.type=visualization_msgs::msg::Marker::TEXT_VIEW_FACING;text.action=visualization_msgs::msg::Marker::ADD;
    text.pose.orientation.w=1;text.pose.position.z=4;text.scale.z=.5;
    text.color.r=1;text.color.g=.9;text.color.b=.2;text.color.a=1;text.text=m.data;label_pub->publish(text);
  }
  Cloud::Ptr read(const std::string& p,size_t limit=2*1024*1024) {
    if(std::filesystem::file_size(p)>limit)throw std::runtime_error("Oversized reference cloud");
    pcl::PointCloud<pcl::PointXYZ> raw;
    if(pcl::io::loadPCDFile(p,raw)<0||raw.empty())throw std::runtime_error("Invalid cloud: "+p);
    auto cloud=std::make_shared<Cloud>();cloud->reserve(raw.size());
    for(const auto &p:raw){if(!p.getVector3fMap().allFinite())throw std::runtime_error("Nonfinite reference cloud");
      pcl::PointXYZI v;v.x=p.x;v.y=p.y;v.z=p.z;v.intensity=0;cloud->push_back(v);}
    return cloud;
  }
  Cloud::Ptr reduce(Cloud::Ptr c) {down_sampling_voxel(*c,leaf);return c;}
  void addReference(const Cloud::Ptr &input,const Mat &scene_from_view,const std::string &kind) {
    if(database.size()>=19000)throw std::runtime_error("BTC candidate array capacity exceeded");
    auto local=reduce(std::make_shared<Cloud>(*input));
    std::vector<BTC> desc;manager->GenerateBtcDescs(local,database.size(),desc);
    const Eigen::Matrix3d rotation=scene_from_view.block<3,3>(0,0);
    const Eigen::Vector3d translation=scene_from_view.block<3,1>(0,3);
    for(auto &d:desc){
      d.center_=rotation*d.center_+translation;
      for(auto *vertex:{&d.binary_A_,&d.binary_B_,&d.binary_C_})vertex->location_=rotation*vertex->location_+translation;
    }
    // Extract single-view features in the same sensor-local representation as
    // live queries, then express geometric locations/normals in the scene.
    auto &planes=manager->plane_cloud_vec_.back();
    const Eigen::Matrix4f view_pose=scene_from_view.cast<float>();
    pcl::transformPointCloudWithNormals(*planes,*planes,view_pose);
    for(auto &d:manager->history_binary_list_.back())d.location_=rotation*d.location_+translation;
    auto world=std::make_shared<Cloud>();pcl::transformPointCloud(*local,*world,scene_from_view);
    manager->AddBtcDescs(desc);database.push_back(world);
    RCLCPP_INFO(get_logger(),"database submap=%zu kind=%s points=%zu descriptors=%zu",database.size()-1,kind.c_str(),world->size(),desc.size());
  }
  std::optional<Mat> confirmationPrior(const Mat &local)const {
    if(confirmation_tracking&&use_full_reference&&manifest.contains("reference_map_file")&&
       good>0&&last_overlap>=.80&&last_mse<=.06)return previous*local;
    return std::nullopt;
  }
  std::vector<std::pair<Mat,btc_adapter::Refinement>> geometricMatches(const Cloud::Ptr &cloud,
      const PlaneCloud::Ptr &planes,const Eigen::Matrix3d &local_rotation){
    std::vector<std::pair<Mat,btc_adapter::Refinement>> results;
    if(!geometry)return results;
    const auto started=std::chrono::steady_clock::now();
    const auto seeds=geometry->propose(planes,local_rotation);
    auto source=std::make_shared<Cloud>(*cloud);down_sampling_voxel(*source,.8);
    std::vector<std::pair<double,Mat>> coarse;
    for(const auto &seed:seeds){
      const auto fit=btc_adapter::refineGravity(source,coarse_target,seed.cast<float>(),local_rotation,
        fitness_limit,overlap_limit,coarse_tree,3.,25);
      if(!fit.converged)continue;const Mat pose=fit.pose.cast<double>();
      const std::pair<Eigen::Vector3d,Eigen::Matrix3d> transform{pose.block<3,1>(0,3),pose.block<3,3>(0,0)};
      const double score=manager->ScorePlanes(planes,global_planes,transform);
      if(score>plane_threshold)coarse.push_back({score,pose});
    }
    std::stable_sort(coarse.begin(),coarse.end(),[](const auto&a,const auto&b){return a.first>b.first;});
    if(coarse.size()>3)coarse.resize(3);
    for(const auto &seed:coarse){
      auto fit=btc_adapter::refineGravity(cloud,global_target,seed.second.cast<float>(),local_rotation,
        fitness_limit,overlap_limit,target_tree);
      RCLCPP_INFO(get_logger(),"GEOMETRIC_SEED plane=%.3f xyz=(%.2f %.2f %.2f) overlap=%.3f mse=%.4f passed=%d",
        seed.first,fit.pose(0,3),fit.pose(1,3),fit.pose(2,3),fit.overlap,fit.mse,int(fit.passed));
      results.push_back({seed.second,std::move(fit)});
    }
    RCLCPP_INFO(get_logger(),"GEOMETRIC_SEARCH seeds=%zu refined=%zu elapsed=%.3fs; whole-map geometry, no position/yaw prior",
      seeds.size(),results.size(),std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count());
    return results;
  }
  bool match(Cloud::Ptr cloud,Mat &result,const std::optional<Mat> &prior=std::nullopt,
      const std::optional<Eigen::Matrix3d> &local_rotation=std::nullopt) {
    // Geometry-equivalent live queries must not select different descriptor
    // subsets merely because voxel hashing or serialization reordered points.
    if(local_rotation)std::sort(cloud->begin(),cloud->end(),[](const auto&a,const auto&b){
      if(a.x!=b.x)return a.x<b.x;if(a.y!=b.y)return a.y<b.y;return a.z<b.z;});
    const auto started=std::chrono::steady_clock::now();
    ++query_id;visual_stamp=now();last_overlap=0;last_mse=1e9;
    if(!diagnostic_dir.empty()){
      std::filesystem::create_directories(diagnostic_dir);
      pcl::io::savePCDFileBinary(diagnostic_dir+"/query.pcd",*cloud);
    }
    const bool accepted=matchImpl(cloud,result,prior,local_rotation);
    if(!diagnostic_dir.empty()){
      Json report={{"query_id",query_id},{"points",cloud->size()},{"accepted",accepted},{"reason",accepted?"MATCH_OK":rejection},
        {"overlap",last_overlap},{"mse",last_mse},{"elapsed_s",std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()}};
      if(accepted){report["scene_from_sensor"]=Json::array();for(int r=0;r<4;++r){Json row=Json::array();for(int c=0;c<4;++c)row.push_back(result(r,c));report["scene_from_sensor"].push_back(row);}}
      std::ofstream(diagnostic_dir+"/match_report.json")<<report.dump(2)<<'\n';
    }
    return accepted;
  }
  bool matchImpl(Cloud::Ptr cloud, Mat& result,const std::optional<Mat> &prior,const std::optional<Eigen::Matrix3d> &local_rotation) {
    const auto started=std::chrono::steady_clock::now();
    status("MATCHING: evaluating new query; previous result is not current confirmation");
    rejection="BTC retrieval rejected";
    show(cloud,query_pub,"btc_query");
    auto empty=std::make_shared<Cloud>();show(empty,target_pub);show(empty,initial_pub);show(empty,aligned_pub);
    std::vector<BTC> descriptors;const auto n=database.size();
    manager->GenerateBtcDescs(cloud,static_cast<int>(n),descriptors);
    visualization_msgs::msg::Marker triangles;triangles.header.frame_id="btc_query";triangles.ns="query_triangles";triangles.id=0;
    triangles.type=visualization_msgs::msg::Marker::LINE_LIST;triangles.action=visualization_msgs::msg::Marker::ADD;
    triangles.pose.orientation.w=1;triangles.scale.x=.04;triangles.color.r=1;triangles.color.g=.25;triangles.color.a=.8;
    auto point=[](const Eigen::Vector3d &v){geometry_msgs::msg::Point p;p.x=v.x();p.y=v.y();p.z=v.z();return p;};
    for(size_t i=0;i<std::min<size_t>(50,descriptors.size());++i){
      auto &d=descriptors[i];for(auto &edge:std::vector<std::pair<Eigen::Vector3d,Eigen::Vector3d>>{
        {d.binary_A_.location_,d.binary_B_.location_},{d.binary_B_.location_,d.binary_C_.location_},{d.binary_C_.location_,d.binary_A_.location_}}){triangles.points.push_back(point(edge.first));triangles.points.push_back(point(edge.second));}
    }
    triangle_pub->publish(triangles);
    visualization_msgs::msg::Marker links=triangles;links.header.frame_id=map_frame;links.ns="matched_vertices";links.points.clear();links.color.r=1;links.color.g=0;links.color.b=1;links_pub->publish(links);
    RCLCPP_INFO(get_logger(),"query points=%zu descriptors=%zu",cloud->size(),descriptors.size());
    if(descriptors.empty()){
      manager->plane_cloud_vec_.resize(n);manager->history_binary_list_.resize(n);
      rejection="NO_DESCRIPTORS: query geometry produced no BTC triangles; ICP not attempted";
      return false;
    }
    BtcSearchStats stats;
    const size_t hypothesis_limit=local_rotation?database.size()*3:static_cast<size_t>(std::max(1,top_k*3));
    auto hypotheses=manager->SearchCandidates(descriptors,hypothesis_limit,&stats,global_planes,plane_threshold);
    RCLCPP_INFO(get_logger(),"BTC stages: rough=%d triangle=%d local_pass=%d global_pass=%d best_local=%.3f best_global=%.3f",
      stats.rough_candidates,stats.triangle_consistent,stats.local_pass,stats.global_pass,stats.best_local,stats.best_global);
    // 查询平面对后面轻量 ICP 后的复核仍然需要，先存一份再从 manager 里清掉
    PlaneCloud::Ptr query_planes;
    if(!manager->plane_cloud_vec_.empty())query_planes=manager->plane_cloud_vec_.back();
    manager->plane_cloud_vec_.resize(n);manager->history_binary_list_.resize(n);
    if(local_rotation){
      std::vector<BtcHypothesis> compatible;
      for(auto h:hypotheses){
        const Eigen::Matrix3d navigation=h.rotation*local_rotation->transpose();
        if((navigation*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ()).norm()>.3473)continue;
        h.rotation=Eigen::AngleAxisd(std::atan2(navigation(1,0),navigation(0,0)),Eigen::Vector3d::UnitZ()).toRotationMatrix()*(*local_rotation);
        const std::pair<Eigen::Vector3d,Eigen::Matrix3d> pose{h.translation,h.rotation};
        h.local_score=manager->ScorePlanes(query_planes,manager->plane_cloud_vec_.at(h.id),pose);
        h.global_score=manager->ScorePlanes(query_planes,global_planes,pose);h.score=std::max(h.local_score,h.global_score);
        compatible.push_back(std::move(h));
      }
      RCLCPP_INFO(get_logger(),"GRAVITY_HYPOTHESES raw=%zu compatible=%zu; acquisition TF supplies gravity, no global position/yaw prior",hypotheses.size(),compatible.size());
      hypotheses.swap(compatible);
    }
    std::optional<btc_adapter::Refinement> continuation;
    double continuation_score=-1;
    if(prior&&query_planes&&!query_planes->empty()) {
      auto checked=local_rotation?btc_adapter::refineGravity(cloud,global_target,prior->cast<float>(),*local_rotation,fitness_limit,overlap_limit,target_tree):
        btc_adapter::refine(cloud,global_target,prior->cast<float>(),fitness_limit,overlap_limit,target_tree);
      const Mat fitted=checked.pose.cast<double>();
      const double displacement=(fitted.block<3,1>(0,3)-prior->block<3,1>(0,3)).norm();
      const double angle=Eigen::Quaterniond(fitted.block<3,3>(0,0)).angularDistance(Eigen::Quaterniond(prior->block<3,3>(0,0)));
      if(checked.passed&&checked.overlap>=.80&&checked.mse<=.06&&displacement<.5&&angle<.15) {
        const std::pair<Eigen::Vector3d,Eigen::Matrix3d> pose{fitted.block<3,1>(0,3),fitted.block<3,3>(0,0)};
        continuation_score=manager->ScorePlanes(query_planes,global_planes,pose);
        if(continuation_score>plane_threshold)continuation=checked;
      }
      RCLCPP_INFO(get_logger(),"CONFIRMATION_TRACK: accepted=%d overlap=%.3f mse=%.4f correction=%.3fm/%.3frad plane=%.3f; fresh global competitors still evaluated",
        int(continuation.has_value()),checked.overlap,checked.mse,displacement,angle,continuation_score);
    }
    std::vector<std::pair<Mat,btc_adapter::Refinement>> geometric;
    if(local_rotation&&!continuation)geometric=geometricMatches(cloud,query_planes,*local_rotation);
    if(hypotheses.empty()&&!continuation&&geometric.empty()){
      if(stats.rough_candidates==0)
        rejection="BTC_RETRIEVAL_REJECTED: descriptor similarity produced no rough candidate; ICP not attempted";
      else if(stats.triangle_consistent==0)
        rejection="BTC_TRIANGLE_REJECTED: no candidate reached >=4 triangles on one transform; ICP not attempted";
      else
        rejection="BTC_PLANE_REJECTED: plane score <= "+std::to_string(plane_threshold)+" on candidate and full reference (best local="
          +std::to_string(stats.best_local)+", best global="+std::to_string(stats.best_global)+"); ICP not attempted";
      return false;
    }
    // 轻量 ICP：三角形位姿只到“大致位置”，先拉近再算平面分，避免在候选阶段误杀正确位姿
    std::stable_sort(hypotheses.begin(),hypotheses.end(),[](const BtcHypothesis&a,const BtcHypothesis&b){return a.score>b.score;});
    if(hypotheses.size()>static_cast<size_t>(top_k*2))hypotheses.resize(static_cast<size_t>(top_k*2));
    std::vector<BtcHypothesis> rescued;
    for(auto &h:hypotheses){
      BtcHypothesis candidate=h;
      if(query_planes&&!query_planes->empty()&&h.score>0.02){
        Mat guess=Mat::Identity();guess.block<3,3>(0,0)=h.rotation;guess.block<3,1>(0,3)=h.translation;
        Cloud::Ptr target=use_full_reference?global_target:database.at(h.id);
        if(local_rotation){
          const auto coarse=btc_adapter::refineGravity(cloud,target,guess.cast<float>(),*local_rotation,fitness_limit,overlap_limit,
            use_full_reference?target_tree:nullptr,1.5,12);
          if(coarse.converged){
            candidate.rotation=coarse.pose.block<3,3>(0,0).cast<double>();candidate.translation=coarse.pose.block<3,1>(0,3).cast<double>();
            const std::pair<Eigen::Vector3d,Eigen::Matrix3d> pose{candidate.translation,candidate.rotation};
            candidate.local_score=manager->ScorePlanes(query_planes,manager->plane_cloud_vec_.at(h.id),pose);
            candidate.global_score=manager->ScorePlanes(query_planes,global_planes,pose);candidate.score=std::max(candidate.local_score,candidate.global_score);
          }
        }else{
        pcl::IterativeClosestPoint<pcl::PointXYZI,pcl::PointXYZI> icp;
        icp.setInputSource(cloud);icp.setInputTarget(target);
        if(use_full_reference)icp.setSearchMethodTarget(target_tree,true);
        icp.setMaxCorrespondenceDistance(1.5);icp.setMaximumIterations(12);icp.setTransformationEpsilon(1e-6);
        Cloud aligned;icp.align(aligned,guess.cast<float>());
        if(icp.hasConverged()){
          const Eigen::Matrix4f refined=icp.getFinalTransformation();
          candidate.rotation=refined.block<3,3>(0,0).cast<double>();
          candidate.translation=refined.block<3,1>(0,3).cast<double>();
          std::pair<Eigen::Vector3d,Eigen::Matrix3d> pose{candidate.translation,candidate.rotation};
          candidate.local_score=manager->ScorePlanes(query_planes,manager->plane_cloud_vec_.at(h.id),pose);
          candidate.global_score=global_planes?manager->ScorePlanes(query_planes,global_planes,pose):-1.0;
          candidate.score=std::max(candidate.local_score,candidate.global_score);
        }
        }
      }
      if(candidate.local_score>plane_threshold||candidate.global_score>plane_threshold)
        rescued.push_back(std::move(candidate));
    }
    RCLCPP_INFO(get_logger(),"BTC rescue: raw=%zu rescued=%zu",hypotheses.size(),rescued.size());
    if(rescued.empty()&&!continuation&&geometric.empty()){
      rejection="BTC_PLANE_REJECTED: plane score <= "+std::to_string(plane_threshold)+" even after ICP refinement (best local="
        +std::to_string(stats.best_local)+", best global="+std::to_string(stats.best_global)+"); ICP not attempted";
      return false;
    }
    std::stable_sort(rescued.begin(),rescued.end(),[](const BtcHypothesis&a,const BtcHypothesis&b){return a.score>b.score;});
    if(static_cast<int>(rescued.size())>top_k)rescued.resize(static_cast<size_t>(top_k));
    hypotheses.swap(rescued);
    std::vector<btc_adapter::Refinement> results;
    for(const auto &h:hypotheses){
      Mat guess=Mat::Identity();guess.block<3,3>(0,0)=h.rotation;guess.block<3,1>(0,3)=h.translation;
      auto target=use_full_reference?global_target:database.at(h.id);
      results.push_back(local_rotation?btc_adapter::refineGravity(cloud,target,guess.cast<float>(),*local_rotation,fitness_limit,overlap_limit,use_full_reference?target_tree:nullptr):
        btc_adapter::refine(cloud,target,guess.cast<float>(),fitness_limit,overlap_limit,use_full_reference?target_tree:nullptr));
      const auto &r=results.back();
      RCLCPP_INFO(get_logger(),"query=%lu hypothesis=%zu candidate=%d local=%.3f global=%.3f target=%s mse=%.4f overlap=%.3f converged=%d passed=%d",
        query_id,results.size(),h.id,h.local_score,h.global_score,use_full_reference?"reference_map":"candidate",r.mse,r.overlap,r.converged,r.passed);
    }
    if(continuation) {
      BtcHypothesis h;h.id=-1;h.score=continuation_score;h.local_score=-1;h.global_score=continuation_score;
      h.rotation=prior->block<3,3>(0,0);h.translation=prior->block<3,1>(0,3);
      hypotheses.push_back(std::move(h));results.push_back(std::move(*continuation));
    }
    for(auto &seed:geometric){
      BtcHypothesis h;h.id=-2;h.score=0;h.rotation=seed.first.block<3,3>(0,0);h.translation=seed.first.block<3,1>(0,3);
      hypotheses.push_back(std::move(h));results.push_back(std::move(seed.second));
    }
    auto selection=btc_adapter::select(results,ambiguity_overlap_margin,ambiguity_mse_margin,hypothesis_translation,hypothesis_angle);
    int shown=selection.best;
    if(shown<0){shown=0;for(size_t i=1;i<results.size();++i)if(results[i].overlap>results[shown].overlap)shown=i;}
    const auto &h=hypotheses[shown];const auto &refined=results[shown];
    const auto &pairs=h.pairs;
    std::pair<int,double> candidate{h.id,h.score};
    std::pair<Eigen::Vector3d,Eigen::Matrix3d> transform{h.translation,h.rotation};
    Mat guess=Mat::Identity();guess.block<3,3>(0,0)=transform.second;guess.block<3,1>(0,3)=transform.first;
    const auto display_target=candidate.first<0?global_target:database.at(candidate.first);
    if(candidate.first<0){auto display=reference_message;display.header.stamp=visual_stamp;target_pub->publish(display);}
    else show(display_target,target_pub);
    auto initial=std::make_shared<Cloud>();pcl::transformPointCloud(*cloud,*initial,guess);show(initial,initial_pub);
    for(size_t i=0;i<std::min<size_t>(50,pairs.size());++i){
      for(auto &vertices:std::vector<std::pair<Eigen::Vector3d,Eigen::Vector3d>>{
        {pairs[i].first.binary_A_.location_,pairs[i].second.binary_A_.location_},
        {pairs[i].first.binary_B_.location_,pairs[i].second.binary_B_.location_},
        {pairs[i].first.binary_C_.location_,pairs[i].second.binary_C_.location_}}){
        links.points.push_back(point(transform.second*vertices.first+transform.first));links.points.push_back(point(vertices.second));
      }
    }
    links_pub->publish(links);

    if(refined.pose.allFinite())show(refined.aligned,aligned_pub);
    if(!diagnostic_dir.empty()){
      std::filesystem::create_directories(diagnostic_dir);
      pcl::io::savePCDFileBinary(diagnostic_dir+"/query.pcd",*cloud);
      pcl::io::savePCDFileBinary(diagnostic_dir+"/target.pcd",*display_target);
      pcl::io::savePCDFileBinary(diagnostic_dir+"/icp_target.pcd",*(use_full_reference?global_target:display_target));
      pcl::io::savePCDFileBinary(diagnostic_dir+"/initial.pcd",*initial);
      pcl::io::savePCDFileBinary(diagnostic_dir+"/aligned.pcd",*refined.aligned);
      std::ofstream f(diagnostic_dir+"/transforms.txt");
      f<<"query "<<query_id<<" candidate "<<h.id<<" btc_score "<<h.score<<"\ninitial\n"<<guess<<"\nfinal\n"<<refined.pose<<"\n";
      for(size_t i=0;i<results.size();++i)f<<"hypothesis "<<hypotheses[i].id<<" overlap "<<results[i].overlap<<" mse "<<results[i].mse<<" passed "<<results[i].passed<<"\n";
    }
    const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
    RCLCPP_INFO(get_logger(),"query=%lu evaluated=%zu selected=%d competitor=%d elapsed=%.3fs",query_id,results.size(),h.id,
      selection.competitor<0?-1:hypotheses[selection.competitor].id,elapsed);
    if(selection.best<0){rejection="ICP_REJECTED_ALL: best overlap="+std::to_string(refined.overlap)+" mse="+std::to_string(refined.mse);return false;}
    if(selection.competitor>=0){rejection="AMBIGUOUS: distinct map poses passed with similar quality; no pose accepted";return false;}
    if(h.id==-2&&(refined.overlap<.80||refined.mse>.06)){rejection="GEOMETRIC_SEED_WEAK: independent map quality below strong initial-seed limits";return false;}
    last_overlap=refined.overlap;last_mse=refined.mse;
    result=refined.pose.cast<double>();return result.allFinite();
  }
 public:
  explicit Global(const rclcpp::NodeOptions &options=rclcpp::NodeOptions()):Node("btc_global_localizer",options),tf(get_clock()),listener(tf) {
    map_dir=declare_parameter<std::string>("map_dir","");
    diagnostic_dir=declare_parameter<std::string>("diagnostic_dir","");
    use_full_reference=declare_parameter("use_full_reference",true);
    confirmation_tracking=declare_parameter("confirmation_tracking",true);
    geometric_seeding=declare_parameter("geometric_seeding",true);
    top_k=declare_parameter("top_k_candidates",3);
    ambiguity_overlap_margin=declare_parameter("ambiguity_overlap_margin",0.05);
    ambiguity_mse_margin=declare_parameter("ambiguity_mse_margin",0.02);
    hypothesis_translation=declare_parameter("hypothesis_translation_tolerance",1.0);
    hypothesis_angle=declare_parameter("hypothesis_angle_tolerance",0.26);
    if(top_k<1||top_k>10||!std::isfinite(ambiguity_overlap_margin)||ambiguity_overlap_margin<0||ambiguity_overlap_margin>1||
       !std::isfinite(ambiguity_mse_margin)||ambiguity_mse_margin<0||!std::isfinite(hypothesis_translation)||hypothesis_translation<=0||
       !std::isfinite(hypothesis_angle)||hypothesis_angle<=0)throw std::runtime_error("Invalid multi-candidate parameters");
    auto cfg=declare_parameter<std::string>("btc_config","");
    leaf=declare_parameter("voxel_size",0.2);window_size=declare_parameter("query_frames",10);
    fitness_limit=declare_parameter("max_fitness",0.10);overlap_limit=declare_parameter("min_overlap",0.65);
    confirmations=declare_parameter("confirmations",3);
    max_query_age=declare_parameter("max_query_age_s",60.);
    query_max_range=declare_parameter("query_max_range_m",32.);
    if(!std::isfinite(query_max_range)||query_max_range<2||query_max_range>100)throw std::runtime_error("Invalid query sensor range");
    map_frame=declare_parameter<std::string>("map_frame","inspection_map");
    local_frame=declare_parameter<std::string>("local_frame","ego_map");
    int stride=declare_parameter("submap_stride",10),radius=declare_parameter("submap_half_frames",5);
    const bool single_views=declare_parameter("single_view_references",true);
    tf_wait_timeout=declare_parameter("tf_wait_timeout_s",.3);
    const int queue_size=declare_parameter("tf_queue_size",16);
    if(!std::isfinite(tf_wait_timeout)||tf_wait_timeout<0||tf_wait_timeout>.45||queue_size<1||queue_size>128)
      throw std::runtime_error("Invalid acquisition-time TF queue bounds");
    tf_queue_size=static_cast<size_t>(queue_size);
    if(map_dir.empty()||cfg.empty()||stride<1||radius<0||radius>20||window_size<1||window_size>30||!std::isfinite(leaf)||leaf<.1||leaf>1||confirmations<3||confirmations>10||!std::isfinite(fitness_limit)||fitness_limit<=0||fitness_limit>.10||!std::isfinite(overlap_limit)||overlap_limit<.65||overlap_limit>1||!std::isfinite(max_query_age)||max_query_age<1||max_query_age>120)throw std::runtime_error("Invalid parameters: map_dir and btc_config are required");
    std::ifstream manifest_file(map_dir+"/manifest.json");manifest_file>>manifest;
    if(manifest.at("schema")!=1||manifest.at("frame_id")!=map_frame)throw std::runtime_error("Invalid map-bound BTC manifest");
    pose_pub=create_publisher<geometry_msgs::msg::PoseStamped>("global_pose",10);
    candidate_pub=create_publisher<std_msgs::msg::String>("/inspection_scene/global_candidate",10);
    status_pub=create_publisher<std_msgs::msg::String>("global_localization/status",rclcpp::QoS(1).transient_local());
    auto visual_qos=rclcpp::QoS(1).transient_local();
    reference_pub=create_publisher<Scan>("btc/reference_cloud",visual_qos);
    query_pub=create_publisher<Scan>("btc/query_cloud",visual_qos);
    target_pub=create_publisher<Scan>("btc/candidate_cloud",visual_qos);
    initial_pub=create_publisher<Scan>("btc/initial_alignment",visual_qos);
    aligned_pub=create_publisher<Scan>("btc/icp_alignment",visual_qos);
    label_pub=create_publisher<visualization_msgs::msg::Marker>("btc/state_marker",visual_qos);
    triangle_pub=create_publisher<visualization_msgs::msg::Marker>("btc/query_triangles",visual_qos);
    links_pub=create_publisher<visualization_msgs::msg::Marker>("btc/match_links",visual_qos);
    display_frames=std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    std::vector<geometry_msgs::msg::TransformStamped> axes;
    for(const auto& frame:std::vector<std::string>{map_frame,"btc_query"}){
      geometry_msgs::msg::TransformStamped t;t.header.frame_id=frame;t.child_frame_id=frame+"_btc_display";t.transform.rotation.w=1;axes.push_back(t);
    }
    display_frames->sendTransform(axes);
    ConfigSetting settings{};load_config_setting(cfg,settings);settings.skip_near_num_=-1000000;
    plane_threshold=declare_parameter("plane_score_threshold",-1.0);
    if(plane_threshold<0)plane_threshold=settings.icp_threshold_;
    manager=std::make_unique<BtcDescManager>(settings);
    debug_input=declare_parameter("debug",false);manager->print_debug_info_=debug_input;
    std::ifstream poses(map_dir+"/poses.txt");if(!poses)throw std::runtime_error("Cannot read poses.txt");
    std::vector<Frame> frames;std::string filename;double x,y,z,w,qx,qy,qz;
    while(poses>>filename>>x>>y>>z>>w>>qx>>qy>>qz){
      Mat p=Mat::Identity();Eigen::Quaterniond q(w,qx,qy,qz);
      if(!std::isfinite(q.norm())||q.norm()<0.5)throw std::runtime_error("Bad pose quaternion");
      p.block<3,3>(0,0)=q.normalized().toRotationMatrix();p.block<3,1>(0,3)=Eigen::Vector3d(x,y,z);
      if(std::filesystem::path(filename).filename()!=filename||!p.allFinite())throw std::runtime_error("Invalid reference row");
      frames.push_back({read(map_dir+"/patches/"+filename),p});
    }
    if(frames.empty()||!poses.eof())throw std::runtime_error("Invalid/empty poses file");
    for(int center=0;center<(int)frames.size();center+=stride){
      auto sub=std::make_shared<Cloud>();
      for(int k=std::max(0,center-radius);k<=std::min((int)frames.size()-1,center+radius);++k){Cloud c;pcl::transformPointCloud(*frames[k].cloud,c,frames[k].pose);*sub+=c;}
      addReference(sub,Mat::Identity(),"temporal");
      if(single_views&&radius>0)addReference(frames[center].cloud,frames[center].pose,"single_view");
    }
    // Final quality is measured against the immutable saved map when present,
    // independently of additional retrieval views and their sampling density.
    const auto fixed_map=manifest.value("reference_map_file",std::string());
    if(!fixed_map.empty()){
      const auto path=btc_adapter::inside(map_dir,fixed_map);
      if(btc_adapter::sha256(path)!=manifest.at("map_sha256").get<std::string>())throw std::runtime_error("Saved reference map checksum mismatch");
      global_target=read(path.string(),512ULL*1024*1024);
    }else{
      global_target=std::make_shared<Cloud>();for(auto &sub:database)*global_target+=*sub;
    }
    const auto view_manifest=manifest.value("views_manifest_file",std::string());
    if(!view_manifest.empty()){
      const auto path=btc_adapter::inside(map_dir,view_manifest);Json views;std::ifstream(path)>>views;
      if(views.at("schema")!=1||views.at("map_id")!=manifest.at("map_id")||views.at("map_digest")!=manifest.at("map_digest")||
         views.at("map_sha256")!=manifest.at("map_sha256")||views.at("views").size()>64)
        throw std::runtime_error("Survey view bank belongs to another map or exceeds capacity");
      for(const auto &entry:views.at("views")){
        const auto file=btc_adapter::inside(path.parent_path(),entry.at("file").get<std::string>());
        const double overlap=entry.at("overlap"),mse=entry.at("mse");
        if(!std::isfinite(overlap)||overlap<.65||overlap>1||!std::isfinite(mse)||mse<0||mse>.10||
           btc_adapter::sha256(file)!=entry.at("sha256").get<std::string>())throw std::runtime_error("Unverified or changed survey view");
        addReference(read(file.string()),btc_adapter::rigid(entry.at("pose")),"survey_ground");
      }
    }
    reduce(global_target);
    target_tree=std::make_shared<btc_adapter::TargetTree>();target_tree->setInputCloud(global_target);
    // 全局平面云：所有参考子图的平面并集，用于候选在完整地图上的几何一致性复核
    global_planes=std::make_shared<PlaneCloud>();
    for(auto &planes:manager->plane_cloud_vec_)if(planes&&!planes->empty())*global_planes+=*planes;
    if(geometric_seeding&&use_full_reference&&manifest.contains("reference_map_file")){
      geometry=std::make_unique<btc_adapter::GeometricSeeds>(global_planes);
      coarse_target=std::make_shared<Cloud>(*global_target);down_sampling_voxel(*coarse_target,.8);
      coarse_tree=std::make_shared<btc_adapter::TargetTree>();coarse_tree->setInputCloud(coarse_target);
    }
    RCLCPP_INFO(get_logger(),"global plane cloud: frames=%zu points=%zu",manager->plane_cloud_vec_.size(),global_planes->size());
    auto reference=std::make_shared<Cloud>(*global_target);
    down_sampling_voxel(*reference,.5);pcl::toROSMsg(*reference,reference_message);reference_message.header.frame_id=map_frame;
    reference_pub->publish(reference_message);
    reference_timer=create_wall_timer(std::chrono::seconds(5),[this](){reference_pub->publish(reference_message);});
    if(declare_parameter("database_only",false)){status("DATABASE_READY: descriptors constructed in memory");rclcpp::shutdown();return;}
    int test_index=declare_parameter("test_keyframe",-1);
    if(test_index>=0){
      if(test_index>=(int)frames.size())throw std::runtime_error("test_keyframe outside database");
      auto query=std::make_shared<Cloud>();
      for(int k=std::max(0,test_index-radius);k<=std::min((int)frames.size()-1,test_index+radius);++k){Cloud c;Mat relative=frames[test_index].pose.inverse()*frames[k].pose;pcl::transformPointCloud(*frames[k].cloud,c,relative);*query+=c;}
      auto smoke_query=reduce(query);
      Mat result;if(!match(smoke_query,result))throw std::runtime_error("Submap smoke test rejected");
      Mat error=frames[test_index].pose.inverse()*result;
      double translation=error.block<3,1>(0,3).norm(),angle=Eigen::AngleAxisd(error.block<3,3>(0,0)).angle();
      std::cout<<"SMOKE_TEST translation_error="<<translation<<" rotation_error_rad="<<angle<<std::endl;
      if(translation>0.3||angle>0.1)throw std::runtime_error("Smoke test matched wrong pose");
      rclcpp::shutdown();return;
    }
    std::string offline=declare_parameter<std::string>("query_pcd","");
    if(!offline.empty()){Mat result;bool ok=match(reduce(read(offline)),result);if(ok)std::cout<<"QUERY_TO_MAP\n"<<result<<std::endl;else throw std::runtime_error("Offline query rejected");rclcpp::shutdown();return;}
    context_sub=create_subscription<std_msgs::msg::String>("/inspection_scene/localization_context",rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr msg){
        ++received_contexts;
        try {
          auto next=Json::parse(msg->data);
          if(next.at("schema")!=1||next.at("map_id")!=manifest.at("map_id")||
             next.at("map_digest")!=manifest.at("map_digest")||next.at("local_frame")!=local_frame||
             next.at("map_frame")!=map_frame)return;
          acceptContext(std::move(next));
        }catch(const std::exception &e){RCLCPP_WARN(get_logger(),"Reject localization context: %s",e.what());}
      });
    scan_sub=create_subscription<Scan>(declare_parameter<std::string>("cloud_topic","/rplidar_ros/out"),rclcpp::SensorDataQoS().keep_last(2),
      std::bind(&Global::callback,this,std::placeholders::_1));
    worker_timer=create_wall_timer(std::chrono::milliseconds(20),[this](){
      const auto tick=std::chrono::steady_clock::now();
      if(debug_input&&std::chrono::duration<double>(tick-last_input_diagnostic).count()>5){
        last_input_diagnostic=tick;
        RCLCPP_INFO(get_logger(),"INPUT_STATE contexts=%lu scans=%lu eligible=%d pending=%zu generation=%lu ros_now=%.3f last_source_ns=%ld",
          received_contexts,received_scans,eligible(),pending.size(),input_generation,now().seconds(),last_stamp);
      }
      if(!eligible()&&input_active){resetInput("CONTEXT_TIMEOUT_OR_INELIGIBLE");input_active=false;}
      finish();processPending();
    });
    status("READY: waiting for eligible scene context and acquisition-time sensor TF");
  }
  ~Global(){if(job.valid())job.wait();}
  bool eligible()const {
    return !context.empty()&&context.value("eligible",false)&&
      std::chrono::duration<double>(std::chrono::steady_clock::now()-context_receipt).count()<1.;
  }
  void acceptContext(Json next){
    if(context.empty()||next.at("session")!=context.at("session")||next.at("epoch")!=context.at("epoch")||
       !next.at("eligible").get<bool>())resetInput(context.empty()?"FIRST_CONTEXT":!next.at("eligible").get<bool>()?"CONTEXT_INELIGIBLE":"CONTEXT_SESSION_OR_EPOCH_CHANGED");
    context=std::move(next);context_receipt=std::chrono::steady_clock::now();input_active=eligible();
  }
  void resetInput(const std::string &reason="EXPLICIT_RESET"){pending.clear();window.clear();good=0;last_stamp=-1;++input_generation;last_input_reset=reason;}
  void callback(const Scan::ConstSharedPtr& scan){
    ++received_scans;
    if(!eligible())return;
    const int64_t stamp=int64_t(scan->header.stamp.sec)*1000000000LL+scan->header.stamp.nanosec;
    const double source_age=(now().nanoseconds()-stamp)*1e-9;
    if(stamp>0&&last_stamp>0&&stamp<last_stamp-500000000LL)resetInput("SOURCE_TIME_REGRESSION");
    if(stamp<=0||source_age<-.1||source_age>.5||stamp<=last_stamp||scan->header.frame_id.empty()||
       uint64_t(scan->width)*scan->height>300000||scan->data.size()>12000000)return;
    // Keep observing acquisition-time continuity while matching in the worker.
    // The intentional compute interval is not a sensor outage and must not
    // reset the independent-window confirmation counter on every query.
    if(last_stamp>0&&(stamp-last_stamp)*1e-9>.5)resetInput("SOURCE_GAP_"+std::to_string((stamp-last_stamp)*1e-9)+"s");
    last_stamp=stamp;
    if(job.valid())return;
    if(pending.size()>=tf_queue_size){pending.pop_front();window.clear();good=0;}
    pending.push_back({scan,std::chrono::steady_clock::now()});
    processPending();
  }
  void processPending(){
    while(eligible()&&!job.valid()&&!pending.empty()){
      const auto item=pending.front();const auto &scan=item.scan;
      const int64_t stamp=int64_t(scan->header.stamp.sec)*1000000000LL+scan->header.stamp.nanosec;
      const double age=(now().nanoseconds()-stamp)*1e-9;
      if(age<-.1||age>.5||(tf_wait_timeout>0&&std::chrono::duration<double>(std::chrono::steady_clock::now()-item.receipt).count()>tf_wait_timeout)){
        pending.pop_front();window.clear();good=0;
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"SENSOR_TF_TIMEOUT: acquisition-time scan dropped");continue;
      }
      Mat pose=Mat::Identity();
      try{
        const auto t=tf.lookupTransform(local_frame,scan->header.frame_id,rclcpp::Time(scan->header.stamp),rclcpp::Duration::from_seconds(0));
        const auto &q=t.transform.rotation;const auto &v=t.transform.translation;Eigen::Quaterniond rotation(q.w,q.x,q.y,q.z);
        if(!rotation.coeffs().allFinite()||std::abs(rotation.norm()-1.)>.01){pending.pop_front();continue;}
        pose.block<3,3>(0,0)=rotation.normalized().toRotationMatrix();pose.block<3,1>(0,3)=Eigen::Vector3d(v.x,v.y,v.z);
      }catch(const std::exception &e){
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"WAIT_SENSOR_TF: %s",e.what());
        if(tf_wait_timeout==0){pending.pop_front();window.clear();good=0;continue;}
        return;
      }
      pending.pop_front();if(pose.allFinite())consume(scan,pose,stamp);
    }
  }
  void consume(const Scan::ConstSharedPtr& scan,const Mat &pose,int64_t stamp){
    auto raw=std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();pcl::fromROSMsg(*scan,*raw);
    if(raw->size()<300||raw->size()>300000)return;
    auto cloud=std::make_shared<Cloud>();cloud->reserve(raw->size());
    for(auto p:*raw)if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&p.getVector3fMap().norm()<query_max_range){
      pcl::PointXYZI point;point.x=p.x;point.y=p.y;point.z=p.z;point.intensity=0;cloud->push_back(point);
    }
    if(cloud->size()<300)return;
    window.push_back({cloud,pose});if((int)window.size()<window_size)return;
    auto query=std::make_shared<Cloud>();
    for(auto &f:window){Cloud c;const Eigen::Matrix4f relative=(pose.inverse()*f.pose).cast<float>();pcl::transformPointCloud(*f.cloud,c,relative);*query+=c;}
    window.clear();pending.clear();reduce(query);auto captured=context;const auto generation=input_generation;
    const auto prior=confirmationPrior(pose);
    job=std::async(std::launch::async,[this,query,pose,stamp,captured,generation,prior](){
      Outcome out;out.local=pose;out.stamp=stamp;out.context=captured;out.generation=generation;
      out.ok=match(query,out.global,prior,Eigen::Matrix3d(pose.block<3,3>(0,0)));return out;
    });
  }
  void finish(){
    if(!job.valid()||job.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return;
    Outcome out;
    try{out=job.get();}catch(const std::exception &e){good=0;status(std::string("MATCH_ERROR: ")+e.what());return;}
    const double source_age=(now().nanoseconds()-out.stamp)*1e-9;
    if(!eligible()||out.generation!=input_generation||out.context.at("session")!=context.at("session")||out.context.at("epoch")!=context.at("epoch")||
       source_age<-.1||source_age>max_query_age){good=0;status("RESULT_STALE_OR_REFERENCE_CHANGED: eligible="+std::to_string(eligible())+
         " generation="+std::to_string(out.generation)+"/"+std::to_string(input_generation)+" source_age_s="+std::to_string(source_age)+" reset="+last_input_reset);return;}
    if(!out.ok){good=0;status("SEARCHING: "+rejection);return;}
    const Mat offset=out.global*out.local.inverse();
    const double step=good>0?(offset.block<3,1>(0,3)-previous.block<3,1>(0,3)).norm():0;
    const double angle=good>0?Eigen::Quaterniond(offset.block<3,3>(0,0)).angularDistance(Eigen::Quaterniond(previous.block<3,3>(0,0))):0;
    bool consistent=good>0&&step<.5&&angle<.15;
    good=consistent?good+1:1;previous=offset;
    if(good<confirmations){status("VERIFYING: confirmations="+std::to_string(good)+"/"+std::to_string(confirmations)+
      " offset_step_m="+std::to_string(step)+" angle_rad="+std::to_string(angle)+"; waiting for independent query windows");return;}
    Json candidate={{"schema",1},{"session",context.at("session")},{"epoch",context.at("epoch")},
      {"map_id",manifest.at("map_id")},{"map_digest",manifest.at("map_digest")},
      {"map_frame",map_frame},{"local_frame",local_frame},{"source_stamp_ns",out.stamp},
      {"query_id",query_id},{"confirmations",good},{"overlap",last_overlap},{"mse",last_mse},{"ambiguous",false},{"scene_from_ego",Json::array()}};
    for(int r=0;r<4;++r){Json row=Json::array();for(int c=0;c<4;++c)row.push_back(offset(r,c));candidate["scene_from_ego"].push_back(row);}
    std_msgs::msg::String message;message.data=candidate.dump();candidate_pub->publish(message);
    geometry_msgs::msg::PoseStamped output;output.header.frame_id=map_frame;output.header.stamp=rclcpp::Time(out.stamp);
    Eigen::Quaterniond q(out.global.block<3,3>(0,0));output.pose.position.x=out.global(0,3);output.pose.position.y=out.global(1,3);output.pose.position.z=out.global(2,3);
    output.pose.orientation.w=q.w();output.pose.orientation.x=q.x();output.pose.orientation.y=q.y();output.pose.orientation.z=q.z();pose_pub->publish(output);
    status("MATCH_ACCEPTED: candidate published; scene ICP and readiness checks still required");
  }
};
#ifndef BTC_LOCALIZER_REGRESSION
int main(int argc,char** argv){rclcpp::init(argc,argv);try{auto n=std::make_shared<Global>();if(rclcpp::ok())rclcpp::spin(n);}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}if(rclcpp::ok())rclcpp::shutdown();return 0;}
#endif
