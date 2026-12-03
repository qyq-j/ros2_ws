#include "Scancontext.h"
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/gicp.h>
#include <fstream>
#include <chrono>
#include <limits>
#include <numeric>
#include <pcl/registration/icp.h>
#include <pcl/kdtree/kdtree_flann.h>
#include "candidate_policy.hpp"
using Cloud=pcl::PointCloud<pcl::PointXYZI>;
Cloud::Ptr load(std::string path){auto c=std::make_shared<Cloud>();if(pcl::io::loadPCDFile(path,*c)<0)throw std::runtime_error(path);return c;}
Cloud::Ptr prep(Cloud::Ptr in,float leaf,bool crop){auto out=std::make_shared<Cloud>();pcl::VoxelGrid<pcl::PointXYZI> v;v.setLeafSize(leaf,leaf,leaf);v.setInputCloud(in);v.filter(*out);if(crop){auto q=std::make_shared<Cloud>();for(auto &p:*out)if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&std::hypot(p.x,p.y)<=40)q->push_back(p);return q;}return out;}

// Rotation-invariant ring key (row statistics of the polar descriptor).
Eigen::VectorXd ring_key(const Eigen::MatrixXd &d){
 Eigen::VectorXd k(d.rows());
 for(int i=0;i<d.rows();++i){double s=0;for(int j=0;j<d.cols();++j)s+=d(i,j);k(i)=s/std::max<Eigen::Index>(1,d.cols());}
 return k;
}
// Angle key (column statistics); used as a cheap yaw-aware verification score.
Eigen::VectorXd angle_key(const Eigen::MatrixXd &d){
 Eigen::VectorXd k(d.cols());
 for(int j=0;j<d.cols();++j){double s=0;for(int i=0;i<d.rows();++i)s+=d(i,j);k(j)=s/std::max<Eigen::Index>(1,d.rows());}
 return k;
}
// Cartesian Context: yaw-rotated 2D occupancy grid in the local frame.
Eigen::MatrixXd make_cc(const Cloud &c,double yaw,float res,float range){
 const int n=std::max(1,int(std::lround(2*range/res)));
 Eigen::MatrixXd m=Eigen::MatrixXd::Zero(n,n);
 const double cy=std::cos(yaw),sy=std::sin(yaw);
 for(const auto &p:c){
  if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
  const double x=cy*p.x-sy*p.y,y=sy*p.x+cy*p.y;
  if(std::abs(x)>range||std::abs(y)>range)continue;
  int ix=int((x+range)/res),iy=int((y+range)/res);
  ix=std::min(n-1,std::max(0,ix));iy=std::min(n-1,std::max(0,iy));
  m(ix,iy)+=1.0;
 }
 const double mx=m.maxCoeff();
 if(mx>0)m/=mx;
 return m;
}
double cc_distance(const Eigen::MatrixXd &a,const Eigen::MatrixXd &b){
 const double na=a.norm(),nb=b.norm();
 if(na<=0||nb<=0)return 1.0;
 const double ab=(a.array()*b.array()).sum();
 return std::max(0.0,1.0-ab/(na*nb));
}
// A patch may contain no geometry inside the Cartesian window (open areas).
// Report such descriptors as unavailable instead of letting them score 1.0.
bool cc_valid(const Eigen::MatrixXd &m){return (m.array()>0).count()>=8;}
Cloud::Ptr crop_cloud(const Cloud::Ptr &in,const Eigen::Vector3f &c,float radius){
 auto out=std::make_shared<Cloud>();
 for(const auto &p:*in){if((Eigen::Vector3f(p.x,p.y,p.z)-c).squaredNorm()<=radius*radius)out->push_back(p);}
 return out;
}

struct ReferenceEntry {int id;std::string name;Eigen::Matrix4f pose;Eigen::MatrixXd desc;Eigen::VectorXd ring;Eigen::VectorXd angle;Eigen::MatrixXd cc;};
int main(int argc,char**argv){
 if(argc<5)return 2;
 bool rank_only=false;
 int regions=6;float separation=8.f,step=2.f,sc_guard=.7f;
 int pos=5;
 if(argc>5 && std::string(argv[5])=="--rank-only"){rank_only=true;pos=6;}
 auto is_flag=[](const char*a){return a&&a[0]=='-'&&a[1]=='-';};
 if(argc>pos&&!is_flag(argv[pos]))regions=std::stoi(argv[pos++]);
 if(argc>pos&&!is_flag(argv[pos]))separation=std::stof(argv[pos++]);
 if(argc>pos&&!is_flag(argv[pos]))step=std::stof(argv[pos++]);
 if(argc>pos&&!is_flag(argv[pos]))sc_guard=std::stof(argv[pos++]);
 // Optional feature flags (all after argv[4]).
 float cc_alpha=-1.f, fine_radius=0.f, coarse_radius=0.f;
 int ring_top=0;
 for(int i=5;i<argc;++i){
  std::string a=argv[i];auto eq=a.find('=');if(eq==std::string::npos)continue;
  const std::string k=a.substr(0,eq),v=a.substr(eq+1);
  if(k=="--cc-alpha")cc_alpha=std::stof(v);
  else if(k=="--ring-top")ring_top=std::stoi(v);
  else if(k=="--fine-radius")fine_radius=std::stof(v);
  else if(k=="--coarse-radius")coarse_radius=std::stof(v);
 }
 const bool use_cc=cc_alpha>=0.f;

 SCManager sc;std::vector<ReferenceEntry> refs;
 std::ifstream f(std::string(argv[1])+"/poses.txt");std::string name;float x,y,z,w,qx,qy,qz;
 while(f>>name>>x>>y>>z>>w>>qx>>qy>>qz){
  ReferenceEntry r;r.id=refs.size();r.name=name;r.pose=Eigen::Matrix4f::Identity();r.pose.block<3,3>(0,0)=Eigen::Quaternionf(w,qx,qy,qz).normalized().toRotationMatrix();r.pose.block<3,1>(0,3)=Eigen::Vector3f(x,y,z);
  auto c=load(std::string(argv[1])+"/patches/"+name);
  Eigen::Matrix4f level=Eigen::Matrix4f::Identity();auto R=r.pose.block<3,3>(0,0).eval();float yaw=std::atan2(R(1,0),R(0,0));
  Eigen::Matrix3f Z=Eigen::AngleAxisf(yaw,Eigen::Vector3f::UnitZ()).toRotationMatrix();level.block<3,3>(0,0)=Z.transpose()*R;
  Cloud lc;pcl::transformPointCloud(*c,lc,level);auto cp=prep(lc.makeShared(),.2,true);
  r.desc=sc.makeScancontext(*cp);
  r.ring=ring_key(r.desc);r.angle=angle_key(r.desc);
  if(use_cc){r.cc=make_cc(*cp,0.0,0.4f,6.0f);}
  r.pose.block<3,3>(0,0)=Z;refs.push_back(r);
 }
 auto query_raw=load(argv[2]);
 auto query=prep(query_raw,.2,true);if(query->empty()||refs.empty())return 3;
 auto qdesc=sc.makeScancontext(*query);
 auto qring=ring_key(qdesc);
 auto qangle=angle_key(qdesc);
 std::vector<Eigen::MatrixXd> qcc;
 std::vector<Eigen::MatrixXd> qcc_neg,qcc_pos;
 if(use_cc){qcc_neg.resize(60);qcc_pos.resize(60);for(int s=0;s<60;++s){
   qcc_neg[s]=make_cc(*query,-s*2*M_PI/60.0,0.4f,6.0f);
   qcc_pos[s]=make_cc(*query, s*2*M_PI/60.0,0.4f,6.0f);}}
 struct Hit{double distance,sc,cc;int shift;ReferenceEntry* r;};
 std::vector<int> order(refs.size());std::iota(order.begin(),order.end(),0);
 if(ring_top>0&&ring_top<int(refs.size())){
  std::sort(order.begin(),order.end(),[&](int a,int b){return (qring-refs[a].ring).lpNorm<1>()<(qring-refs[b].ring).lpNorm<1>();});
  order.resize(ring_top);
 }
 std::vector<Hit> hits;
 for(int idx:order){auto&r=refs[idx];auto d=sc.distanceBtnScanContext(qdesc,r.desc);if(!std::isfinite(d.first))continue;
  double cc=-1.0;
  bool cc_ok=use_cc&&cc_valid(r.cc);
  if(cc_ok){
   const int sh=std::min(59,std::max(0,d.second));
   cc_ok=cc_valid(qcc_neg[sh])||cc_valid(qcc_pos[sh]);
   if(cc_ok)cc=std::min(cc_distance(qcc_neg[sh],r.cc),cc_distance(qcc_pos[sh],r.cc));
  }
  const double fused=(use_cc&&cc>=0.0)?double(cc_alpha)*d.first+(1.0-cc_alpha)*cc:d.first;
  hits.push_back({fused,d.first,cc,d.second,&r});
 }
 std::sort(hits.begin(),hits.end(),[](auto&a,auto&b){return a.distance<b.distance;});
 std::ofstream ranking(std::string(argv[4])+"/ranking.tsv");
 ranking<<"rank\tid\tdistance\tsc_distance\tcc_distance\tx\ty\tz\tshift\n";
 for(size_t k=0;k<hits.size();++k){auto &h=hits[k];auto t=h.r->pose.block<3,1>(0,3);ranking<<k<<"\t"<<h.r->id<<"\t"<<h.distance<<"\t"<<h.sc<<"\t"<<h.cc<<"\t"<<t.x()<<"\t"<<t.y()<<"\t"<<t.z()<<"\t"<<h.shift<<"\n";}
 ranking.close();
 if(rank_only)return 0;

 auto started=std::chrono::steady_clock::now();
 auto coarse_expired=[&](){return std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()>9.;};
 auto over_budget=[&](){return std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count()>18.;};
 std::vector<Eigen::Vector3f> positions;std::vector<double> scores;
 for(auto& h:hits){positions.push_back(h.r->pose.block<3,1>(0,3));scores.push_back(h.distance);}
 auto selected=diverse_regions(positions,scores,regions,separation,sc_guard);
 auto map=prep(load(argv[3]),.2,false);auto coarse_map_full=prep(map,.5,false);auto coarse_query=prep(query,.5,false);
 struct Quality{double overlap,mse;};
 auto quality_with=[&](const Eigen::Matrix4f&T,const Cloud::Ptr&target){
  pcl::KdTreeFLANN<pcl::PointXYZI> tree;tree.setInputCloud(target);
  size_t close=0;double sum=0;size_t bounded=0;std::vector<int> idx(1);std::vector<float>d(1);
  for(auto&p:*coarse_query){Eigen::Vector4f v=T*Eigen::Vector4f(p.x,p.y,p.z,1);pcl::PointXYZI q;q.x=v.x();q.y=v.y();q.z=v.z();if(tree.nearestKSearch(q,1,idx,d)>0){if(d[0]<1.f)++close;if(d[0]<9.f){sum+=d[0];++bounded;}}}
  return Quality{target->empty()?0.0:double(close)/coarse_query->size(),bounded?sum/bounded:1e9};};
 auto better=[](const Quality&a,const Quality&b){return a.overlap>b.overlap||(a.overlap==b.overlap&&a.mse<b.mse);};
 pcl::IterativeClosestPoint<pcl::PointXYZI,pcl::PointXYZI> coarse;
 coarse.setInputSource(coarse_query);coarse.setMaximumIterations(15);coarse.setMaxCorrespondenceDistance(3.0);coarse.setTransformationEpsilon(1e-4);
 struct Proposal{size_t hit,region,seed;Eigen::Matrix4f initial,pose;Quality score;};std::vector<Proposal> proposals, alternatives;
 std::ofstream attempts(std::string(argv[4])+"/attempts.tsv");attempts<<"region\tcandidate\tseed\toverlap_1m\tbounded_mse_3m\n";
 std::ofstream trace(std::string(argv[4])+"/registration_trace.tsv");
 trace<<"stage\tcandidate\tseed\tconverged\toverlap_1m\tbounded_mse_3m\tx\ty\tz\troll_deg\tpitch_deg\tyaw_deg\n";
 auto record=[&](const char* stage,int candidate,size_t seed,bool converged,const Quality& q,const Eigen::Matrix4f& T){
  constexpr double degrees=180.0/M_PI;
  const double roll=std::atan2(T(2,1),T(2,2))*degrees;
  const double pitch=std::atan2(-T(2,0),std::hypot(T(2,1),T(2,2)))*degrees;
  const double yaw=std::atan2(T(1,0),T(0,0))*degrees;
  trace<<stage<<"\t"<<candidate<<"\t"<<seed<<"\t"<<converged<<"\t"<<q.overlap<<"\t"<<q.mse
       <<"\t"<<T(0,3)<<"\t"<<T(1,3)<<"\t"<<T(2,3)<<"\t"<<roll<<"\t"<<pitch<<"\t"<<yaw<<"\n";
 };
 const Quality unavailable{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::quiet_NaN()};
 int coarse_calls=0;
 std::ofstream region_log(std::string(argv[4])+"/regions.tsv");region_log<<"slot\tcandidate\tdistance\tx\ty\tz\n";
 for(size_t n=0;n<selected.size();++n){auto k=selected[n];auto t=positions[k];region_log<<n<<"\t"<<hits[k].r->id<<"\t"<<hits[k].distance<<"\t"<<t.x()<<"\t"<<t.y()<<"\t"<<t.z()<<"\n";}region_log.close();
 std::vector<Cloud::Ptr> region_coarse(selected.size()),region_fine(selected.size());
 for(size_t region=0;region<selected.size();++region){size_t k=selected[region];auto&h=hits[k];
  const Eigen::Vector3f center=h.r->pose.block<3,1>(0,3);
  if(coarse_radius>0){auto local=crop_cloud(map,center,coarse_radius);region_coarse[region]=prep(local,.5,false);region_fine[region]=(fine_radius>0)?prep(crop_cloud(map,center,fine_radius),.2,false):prep(local,.2,false);}
  else {region_coarse[region]=coarse_map_full;region_fine[region]=map;}
  if(region_coarse[region]->size()<100)region_coarse[region]=coarse_map_full;
  if(region_fine[region]->size()<100)region_fine[region]=map;
  std::cout<<"[REGION] slot="<<region<<" rank="<<k<<" candidate="<<h.r->id<<" distance="<<h.distance<<" center="<<positions[k].transpose()<<" coarse_pts="<<region_coarse[region]->size()<<" fine_pts="<<region_fine[region]->size()<<std::endl;
  Eigen::Matrix4f yaw=Eigen::Matrix4f::Identity();yaw.block<3,3>(0,0)=Eigen::AngleAxisf(-h.shift*2*M_PI/60,Eigen::Vector3f::UnitZ()).toRotationMatrix();
  Eigen::Matrix4f center_guess=h.r->pose*yaw;auto seeds=nearby_seeds(center_guess,step);
  std::vector<std::pair<Quality,size_t>> seed_scores;
  for(size_t j=0;j<seeds.size();++j){auto score=quality_with(seeds[j],region_coarse[region]);record("seed",h.r->id,j,false,score,seeds[j]);seed_scores.push_back({score,j});attempts<<region<<"\t"<<h.r->id<<"\t"<<j<<"\t"<<score.overlap<<"\t"<<score.mse<<"\n";}
  std::sort(seed_scores.begin(),seed_scores.end(),[&](auto&a,auto&b){return better(a.first,b.first);});
  Proposal best{k,region,0,center_guess,center_guess,Quality{-1,1e9}};
  Proposal second=best;
  for(size_t j=0;j<std::min(size_t(2),seed_scores.size());++j){if(coarse_expired())break;
   const auto seed_id=seed_scores[j].second;
   const auto& seed=seeds[seed_id];Cloud aligned;coarse.setInputTarget(region_coarse[region]);coarse.align(aligned,seed);++coarse_calls;
   const auto T=coarse.getFinalTransformation();
   if(!coarse.hasConverged()){record("coarse",h.r->id,seed_id,false,unavailable,T);continue;}
   const auto q=quality_with(T,region_coarse[region]);
   record("coarse",h.r->id,seed_id,true,q,T);
   Proposal result{k,region,seed_id,seed,T,q};
   if(better(q,best.score)){second=best;best=result;}else{second=result;}
  }
  if(best.score.overlap>=.2){
   record("proposal",h.r->id,best.seed,true,best.score,best.pose);
   proposals.push_back(best);
   if(second.score.overlap>=.2 && best.score.overlap-second.score.overlap<=.10)alternatives.push_back(second);
  }
 }
 std::sort(proposals.begin(),proposals.end(),[&](auto&a,auto&b){return better(a.score,b.score);});
 const size_t primary_count=std::min(size_t(3),proposals.size());
 proposals.resize(primary_count);
 const Proposal* extra=nullptr;
 float largest_separation=1.0f;
 for(const auto& alternate:alternatives){
  for(const auto& primary:proposals){
   if(primary.hit!=alternate.hit)continue;
   const float sep=(primary.pose.block<3,1>(0,3)-alternate.pose.block<3,1>(0,3)).norm();
   if(sep>largest_separation){largest_separation=sep;extra=&alternate;}
  }
 }
 if(extra)proposals.push_back(*extra);
 pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZI,pcl::PointXYZI> g;g.setInputSource(query);g.setMaximumIterations(40);g.setTransformationEpsilon(1e-6);g.setMaxCorrespondenceDistance(1.0);
 std::ofstream meta(std::string(argv[4])+"/candidates.tsv");meta<<"output\tcandidate\tsc_distance\tcoarse_overlap_1m\tseed\thypothesis\n";
 int fine_calls=0;
 for(size_t k=0;k<proposals.size();++k){if(over_budget())break;auto&p=proposals[k];auto&h=hits[p.hit];Cloud aligned;
  const auto& target=region_fine.empty()?map:region_fine[std::min(region_fine.size()-1,p.region)];
  g.setInputTarget(target);g.align(aligned,p.pose);++fine_calls;
  std::cout<<"[GICP] output="<<k<<" candidate="<<h.r->id<<" coarse_overlap="<<p.score.overlap<<" converged="<<g.hasConverged()<<" target_pts="<<target->size()<<std::endl;
  record("gicp",h.r->id,p.seed,g.hasConverged(),unavailable,g.getFinalTransformation());
  if(!g.hasConverged())continue;
  std::string stem=std::string(argv[4])+"/candidate_"+std::to_string(k);Cloud initial;pcl::transformPointCloud(*query,initial,p.initial);pcl::io::savePCDFileBinary(stem+"_initial.pcd",initial);
  pcl::io::savePCDFileBinary(stem+".pcd",aligned);std::ofstream o(stem+".txt");o.precision(10);o<<g.getFinalTransformation()<<std::endl;
  meta<<k<<"\t"<<h.r->id<<"\t"<<h.sc<<"\t"<<p.score.overlap<<"\t"<<p.seed<<"\t"<<(k<primary_count?"primary":"alternate")<<"\n";
 }
 std::cout<<"[BUDGET] regions="<<selected.size()<<" coarse_calls="<<coarse_calls<<" fine_calls="<<fine_calls<<" expired="<<over_budget()<<std::endl;
}
