// Experimental offline adapter: official iBTC mixed descriptors, then PCL ICP.
// Reference and query are isolated; queries are NEVER added to the database.
#include "include/ibtc.h"
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <memory>
using Cloud=pcl::PointCloud<pcl::PointXYZI>;
using Planes=pcl::PointCloud<pcl::PointXYZINormal>;
struct Frame {Cloud::Ptr cloud{new Cloud};Planes::Ptr planes{new Planes};std::vector<STD> descriptors;};
struct Engine {
  ConfigSetting cfg;
  std::vector<std::vector<__m128i>> briefs;
  std::unordered_map<STD_LOC,std::vector<STD>> geometry,visual;
  std::vector<Frame> refs;
  std::fstream debug;
  Engine(std::string config,std::string log):debug(log,std::ios::out){load_config_setting(config,cfg);cfg.skip_near_num_=0;}
  Frame extract(std::istream &in,int id,int &visual_count) {
    Frame f;std::string path;int n;
    if(!(in>>path>>n)) throw std::runtime_error("Invalid manifest");
    if(pcl::io::loadPCDFile(path,*f.cloud)<0)throw std::runtime_error("PCD load failed");
    std::unordered_map<VOXEL_LOC,OctoTree*> vox;
    init_voxel_map(cfg,*f.cloud,vox);get_plane(vox,f.planes);
    std::vector<Plane*> planes,merged;
    get_project_plane(cfg,vox,planes);std::sort(planes.begin(),planes.end(),plane_greater_sort);
    std::vector<BinaryDescriptor> binary;
    if(!planes.empty()) {
      merge_plane(cfg,planes,merged);std::sort(merged.begin(),merged.end(),plane_greater_sort);
      binary_extractor(cfg,merged,f.cloud,binary);
    }
    visual_count=0;
    // Spatial suppression across images limits repeated visual landmarks.
    std::vector<Eigen::Vector3d> selected;
    for(int im=0;im<n;++im){
      std::string image_path,points_path;double stamp;in>>image_path>>points_path>>stamp;
      cv::Mat image=cv::imread(image_path,cv::IMREAD_GRAYSCALE);
      if(image.empty())throw std::runtime_error("Image load failed");
      std::ifstream points(points_path);std::vector<cv::Point2f> corners;std::vector<Eigen::Vector3d> xyz;
      float u,v;double x,y,z;
      while(points>>u>>v>>x>>y>>z){
        if(u<30||v<30||u>=image.cols-30||v>=image.rows-30)continue;
        Eigen::Vector3d point(x,y,z);bool close=false;
        for(auto &s:selected)if((s-point).squaredNorm()<.25){close=true;break;}
        if(close)continue;selected.push_back(point);corners.emplace_back(u,v);xyz.push_back(point);
      }
      if(corners.empty())continue;
      cv::Mat sum(image.rows+1,image.cols+1,CV_32S,cv::Scalar(0));
      cv::Mat desc(corners.size()+1,64,CV_8U,cv::Scalar(0));
      std::vector<std::vector<__m128i>> extracted;
      extract_brief_fromimage(corners,image,sum,desc,extracted);
      if(extracted.size()!=xyz.size())throw std::runtime_error("BRIEF size mismatch");
      for(size_t k=0;k<xyz.size();++k){
        BinaryDescriptor b;b.location_=xyz[k];b.summary_=0;b.harrisR_=1;
        b.breif_obs_t=stamp;b.brf_idx=briefs.size();briefs.push_back(extracted[k]);binary.push_back(b);++visual_count;
      }
    }
    if(binary.size()>=3)generate_std(cfg,binary,id,f.descriptors);
    for(auto &v:vox)delete v.second;
    return f;
  }
};
int main(int argc,char**argv){
  if(argc!=5){std::cerr<<"Usage: ibtc_offline_eval config reference_frames query_frames results.csv\n";return 2;}
  try {
    Engine e(argv[1],std::string(argv[4])+".debug");
    std::ifstream ref(argv[2]);std::ifstream query_file;
    bool streaming=std::string(argv[3])=="-";
    if(!streaming)query_file.open(argv[3]);
    std::istream &query=streaming?std::cin:query_file;
    if(!ref||!query)throw std::runtime_error("Manifest missing");
    int id=0;
    while(ref>>std::ws&&!ref.eof()){
      int count=0;auto f=e.extract(ref,id,count);
      add_STD(e.geometry,f.descriptors);add_STD_brf(e.visual,f.descriptors);
      std::cout<<"REFERENCE "<<id<<" visual="<<count<<" descriptors="<<f.descriptors.size()<<std::endl;
      e.refs.push_back(std::move(f));++id;
    }
    if(e.refs.empty())throw std::runtime_error("Empty reference");
    std::ofstream csv(argv[4]);csv<<"query,visual_points,descriptors,candidate,visual_match,plane_score,icp_mse,overlap,accepted,seconds,tx,ty,tz,qx,qy,qz,qw\n";
    int qi=0;
    while(query>>std::ws&&!query.eof()){
      auto begin=std::chrono::steady_clock::now();int count=0;size_t brief_begin=e.briefs.size();
      // Query IDs need only be beyond reference IDs; never store query descriptors.
      auto f=e.extract(query,id+100,count);
      std::vector<STDMatchList> candidates;
      if(!f.descriptors.empty())rgb_candidate_searcher(e.cfg,e.geometry,e.visual,f.descriptors,candidates,e.briefs,e.debug);
      int best=-1;bool rgb=false;double score=0,mse=-1,overlap=0;bool accepted=false;
      Eigen::Matrix4f transform=Eigen::Matrix4f::Identity();
      for(auto &candidate:candidates){
        int r=candidate.match_frame_;if(r<0||r>=int(e.refs.size())||candidate.match_list_.empty())continue;
        bool fine=false,is_rgb=false;Eigen::Matrix3d R;Eigen::Vector3d t;
        std::vector<std::pair<STD,STD>> good,bad;
        rgb_fine_loop_detection_tbb(e.cfg,candidate.match_list_,fine,R,t,good,bad,is_rgb,r,e.debug);
        // This upstream revision never assigns its is_rgb_case output argument.
        // Identify the branch from the inlier descriptor itself.
        is_rgb=!good.empty()&&good.front().second.binary_A_.summary_==0;
        if(!fine)continue;
        double s=geometric_verify(e.cfg,f.planes,e.refs[r].planes,R,t);
        if(s<=score)continue;
        score=s;best=r;rgb=is_rgb;transform.block<3,3>(0,0)=R.cast<float>();transform.block<3,1>(0,3)=t.cast<float>();
      }
      if(best>=0&&score>=.3){
        pcl::IterativeClosestPoint<pcl::PointXYZI,pcl::PointXYZI> icp;
        icp.setInputSource(f.cloud);icp.setInputTarget(e.refs[best].cloud);
        icp.setMaxCorrespondenceDistance(.8);icp.setMaximumIterations(40);icp.setTransformationEpsilon(1e-7);
        Cloud aligned;icp.align(aligned,transform);
        if(icp.hasConverged()){
          transform=icp.getFinalTransformation();
          pcl::KdTreeFLANN<pcl::PointXYZI> tree;tree.setInputCloud(e.refs[best].cloud);
          std::vector<int> index(1);std::vector<float> distance(1);double sum=0;size_t hits=0;
          for(auto &p:aligned)if(tree.nearestKSearch(p,1,index,distance)&&distance[0]<.25){sum+=distance[0];++hits;}
          overlap=double(hits)/std::max<size_t>(1,aligned.size());mse=hits?sum/hits:-1;
          accepted=hits>100&&overlap>=.6&&mse>=0&&mse<=.1;
        }
      }
      Eigen::Quaternionf q(transform.block<3,3>(0,0));
      double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
      csv<<qi<<','<<count<<','<<f.descriptors.size()<<','<<best<<','<<rgb<<','<<score<<','<<mse<<','<<overlap<<','<<accepted<<','<<seconds;
      for(int k=0;k<3;++k)csv<<','<<transform(k,3);
      csv<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<'\n';csv.flush();
      std::cout<<"QUERY "<<qi<<" candidate="<<best<<" visual="<<rgb<<" plane="<<score<<" mse="<<mse<<" overlap="<<overlap<<" accepted="<<accepted<<std::endl;
      e.briefs.resize(brief_begin);++qi;
    }
    return 0;
  }catch(const std::exception &err){std::cerr<<err.what()<<std::endl;return 1;}
}
