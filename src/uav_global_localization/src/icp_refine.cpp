#include "icp_refine.hpp"
#include <pcl/registration/icp.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/cloud_iterator.h>
#include <optional>
namespace btc_adapter {
namespace {
class GravityFit:public pcl::registration::TransformationEstimation<pcl::PointXYZI,pcl::PointXYZI,float> {
  using Iterator=pcl::ConstCloudIterator<pcl::PointXYZI>;
  static void fit(Iterator a,Iterator b,Matrix4 &out){
    Eigen::Vector3d ca=Eigen::Vector3d::Zero(),cb=ca;size_t count=0;
    for(;a.isValid()&&b.isValid();++a,++b){ca+=a->getVector3fMap().cast<double>();cb+=b->getVector3fMap().cast<double>();++count;}
    out.setIdentity();if(count<3)return;ca/=count;cb/=count;a.reset();b.reset();double cosine=0,sine=0;
    for(;a.isValid()&&b.isValid();++a,++b){const Eigen::Vector3d x=a->getVector3fMap().cast<double>()-ca,y=b->getVector3fMap().cast<double>()-cb;
      cosine+=x.x()*y.x()+x.y()*y.y();sine+=x.x()*y.y()-x.y()*y.x();}
    const Eigen::Matrix3d rotation=Eigen::AngleAxisd(std::atan2(sine,cosine),Eigen::Vector3d::UnitZ()).toRotationMatrix();
    out.topLeftCorner<3,3>()=rotation.cast<float>();out.topRightCorner<3,1>()=(cb-rotation*ca).cast<float>();
  }
 public:
  void estimateRigidTransformation(const Cloud&a,const Cloud&b,Matrix4&out)const override{fit(Iterator(a),Iterator(b),out);}
  void estimateRigidTransformation(const Cloud&a,const pcl::Indices&i,const Cloud&b,Matrix4&out)const override{fit(Iterator(a,i),Iterator(b),out);}
  void estimateRigidTransformation(const Cloud&a,const pcl::Indices&i,const Cloud&b,const pcl::Indices&j,Matrix4&out)const override{fit(Iterator(a,i),Iterator(b,j),out);}
  void estimateRigidTransformation(const Cloud&a,const Cloud&b,const pcl::Correspondences&c,Matrix4&out)const override{fit(Iterator(a,c,true),Iterator(b,c,false),out);}
};
Refinement run(Cloud::ConstPtr source,Cloud::ConstPtr target,const Eigen::Matrix4f &guess,
  double max_mse,double min_overlap,TargetTree::Ptr tree,const std::optional<Eigen::Matrix3d> &gravity,
  double correspondence,int iterations){
  Refinement r;
  if(source->empty()||target->empty()||!guess.allFinite()) return r;
  auto prepared=source;Eigen::Matrix4f basis=Eigen::Matrix4f::Identity(),initial=guess;
  if(gravity){
    if(!gravity->allFinite()||(gravity->transpose()*(*gravity)-Eigen::Matrix3d::Identity()).norm()>1e-4||std::abs(gravity->determinant()-1)>1e-4)return r;
    basis.topLeftCorner<3,3>()=gravity->cast<float>();auto rotated=std::make_shared<Cloud>();pcl::transformPointCloud(*source,*rotated,basis);prepared=rotated;
    initial=guess*basis.transpose();const double yaw=std::atan2(initial(1,0),initial(0,0));
    initial.topLeftCorner<3,3>()=Eigen::AngleAxisf(yaw,Eigen::Vector3f::UnitZ()).toRotationMatrix();
  }
  pcl::IterativeClosestPoint<pcl::PointXYZI,pcl::PointXYZI> icp;
  if(gravity)icp.setTransformationEstimation(pcl::make_shared<GravityFit>());
  icp.setInputSource(prepared);icp.setInputTarget(target);
  if(!tree){tree=std::make_shared<TargetTree>();tree->setInputCloud(target);}
  icp.setSearchMethodTarget(tree,true);
  icp.setMaxCorrespondenceDistance(correspondence);icp.setMaximumIterations(iterations);
  icp.align(*r.aligned,initial);r.pose=icp.getFinalTransformation()*basis;
  if(gravity){
    const Eigen::Matrix3d navigation=r.pose.topLeftCorner<3,3>().cast<double>()*gravity->transpose();
    r.pose.topLeftCorner<3,3>()=(Eigen::AngleAxisd(std::atan2(navigation(1,0),navigation(0,0)),Eigen::Vector3d::UnitZ()).toRotationMatrix()*(*gravity)).cast<float>();
    pcl::transformPointCloud(*source,*r.aligned,r.pose);
  }
  r.converged=icp.hasConverged()&&r.pose.allFinite();
  if(!r.converged||r.aligned->empty())return r;
  r.mse=icp.getFitnessScore(.75*.75);
  size_t hits=0;std::vector<int> ids(1);std::vector<float> distances(1);
  for(const auto&p:*r.aligned)
    if(tree->nearestKSearch(p,1,ids,distances)>0&&distances[0]<.09)++hits;
  r.overlap=double(hits)/r.aligned->size();
  r.passed=std::isfinite(r.mse)&&r.mse<=max_mse&&r.overlap>=min_overlap;
  return r;
}
}
Refinement refine(Cloud::ConstPtr source,Cloud::ConstPtr target,const Eigen::Matrix4f& guess,double max_mse,double min_overlap,TargetTree::Ptr tree){
  return run(source,target,guess,max_mse,min_overlap,tree,std::nullopt,.75,40);
}
Refinement refineGravity(Cloud::ConstPtr source,Cloud::ConstPtr target,const Eigen::Matrix4f& guess,
  const Eigen::Matrix3d& local_from_sensor,double max_mse,double min_overlap,TargetTree::Ptr tree,double correspondence,int iterations){
  return run(source,target,guess,max_mse,min_overlap,tree,local_from_sensor,correspondence,iterations);
}
}
