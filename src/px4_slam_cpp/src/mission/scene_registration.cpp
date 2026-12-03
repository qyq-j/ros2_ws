#include <px4_slam_cpp/inspection_scene.hpp>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/transformation_estimation.h>
#include <pcl/cloud_iterator.h>
#include <pcl/features/normal_3d.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>

namespace inspection_scene {
namespace {
// Both navigation frames are ENU. A local scan must not redefine gravity:
// fitting roll/pitch to a noisy wall creates an error proportional to distance
// from takeoff, even though the initial residual looks excellent.
class GravityFit : public pcl::registration::TransformationEstimation<pcl::PointXYZ,pcl::PointXYZ,float> {
    using Iterator=pcl::ConstCloudIterator<pcl::PointXYZ>;
    static void fit(Iterator a,Iterator b,Matrix4 &out) {
        Eigen::Vector3d ca=Eigen::Vector3d::Zero(),cb=ca;size_t count=0;
        for(;a.isValid()&&b.isValid();++a,++b){ca+=a->getVector3fMap().cast<double>();cb+=b->getVector3fMap().cast<double>();++count;}
        out.setIdentity();if(count<3)return;ca/=count;cb/=count;a.reset();b.reset();
        double cosine=0,sine=0;
        for(;a.isValid()&&b.isValid();++a,++b) {
            const Eigen::Vector3d x=a->getVector3fMap().cast<double>()-ca,y=b->getVector3fMap().cast<double>()-cb;
            cosine+=x.x()*y.x()+x.y()*y.y();sine+=x.x()*y.y()-x.y()*y.x();
        }
        const Eigen::Matrix3d rotation=Eigen::AngleAxisd(std::atan2(sine,cosine),Eigen::Vector3d::UnitZ()).toRotationMatrix();
        out.topLeftCorner<3,3>()=rotation.cast<float>();out.topRightCorner<3,1>()=(cb-rotation*ca).cast<float>();
    }
public:
    void estimateRigidTransformation(const Cloud &a,const Cloud &b,Matrix4 &out)const override {fit(Iterator(a),Iterator(b),out);}
    void estimateRigidTransformation(const Cloud &a,const pcl::Indices &i,const Cloud &b,Matrix4 &out)const override {fit(Iterator(a,i),Iterator(b),out);}
    void estimateRigidTransformation(const Cloud &a,const pcl::Indices &i,const Cloud &b,const pcl::Indices &j,Matrix4 &out)const override {fit(Iterator(a,i),Iterator(b,j),out);}
    void estimateRigidTransformation(const Cloud &a,const Cloud &b,const pcl::Correspondences &c,Matrix4 &out)const override {fit(Iterator(a,c,true),Iterator(b,c,false),out);}
};
}
Match registerCloud(const Cloud::ConstPtr &source,const Cloud::ConstPtr &map,
                    const Pose &guess,const Eigen::Vector3d &center,const SceneCoverage *coverage) {
    Match result;result.reason="INSUFFICIENT_POINTS";
    if(!guess.matrix().allFinite()||!center.allFinite()||!source||!map)return result;
    auto local=Cloud::Ptr(new Cloud),target=Cloud::Ptr(new Cloud);
    const Eigen::Vector3d predicted=guess*center;
    for(const auto &p:*source)if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&
        (p.getVector3fMap().cast<double>()-center).norm()<32)local->push_back(p);
    for(const auto &p:*map)if((p.getVector3fMap().cast<double>()-predicted).norm()<42)target->push_back(p);
    if(coverage) {
        const size_t total=local->size();
        auto supported=Cloud::Ptr(new Cloud);
        for(const auto &p:*local) {
            const Eigen::Vector3d point=guess*p.getVector3fMap().cast<double>();
            if(coverage->contains(point))supported->push_back(p);
        }
        result.coverage_fraction=total?double(supported->size())/total:0.;
        result.reason="SCENE_LOW_HISTORICAL_COVERAGE";
        // Restrict ICP to previously observed volume. Keep a hard minimum on
        // total independent support; unknown areas may not invent a pose.
        if(result.coverage_fraction<.35||supported->size()<300)return result;
        local=supported;
    }
    if(local->size()<300||target->size()<300)return result;
    Pose estimate=guess;
    estimate.linear()=Eigen::AngleAxisd(std::atan2(guess.linear()(1,0),guess.linear()(0,0)),Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Cloud::Ptr fine_source,fine_target;
    for(double leaf:{.8,.3}) {
        auto from=Store::downsample(local,leaf,12000),to=Store::downsample(target,leaf,120000);
        if(from->size()<200||to->size()<200)return result;
        pcl::IterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> icp;
        icp.setTransformationEstimation(pcl::make_shared<GravityFit>());
        icp.setInputSource(from);icp.setInputTarget(to);
        // A fresh PX4 heading can differ by 20-25 degrees from the saved
        // frame. PCL also reports convergence on its iteration limit: 35 fine
        // iterations left real scans above the residual gate, then every
        // retry restarted from the same coarse guess. Allow bounded progress
        // to the normal convergence test; quality gates below stay unchanged.
        icp.setMaximumIterations(leaf>.5?35:120);
        icp.setMaxCorrespondenceDistance(leaf>.5?4.0:.8);
        icp.setTransformationEpsilon(1e-7);icp.setEuclideanFitnessEpsilon(1e-6);
        Cloud aligned;icp.align(aligned,estimate.matrix().cast<float>());
        result.reason="ICP_NOT_CONVERGED";if(!icp.hasConverged())return result;
        estimate.matrix()=icp.getFinalTransformation().cast<double>();
        // Eigen::Isometry inverse assumes an orthonormal rotation. Repeated
        // float ICP products otherwise scale re-expressed mission coordinates.
        estimate.linear()=Eigen::AngleAxisd(std::atan2(estimate.linear()(1,0),estimate.linear()(0,0)),Eigen::Vector3d::UnitZ()).toRotationMatrix();
        if(leaf<.5){fine_source=from;fine_target=to;}
    }
    result.scene_from_ego=estimate;
    const Pose correction=guess.inverse()*estimate;
    const Eigen::Vector3d gravity=correction.linear()*Eigen::Vector3d::UnitZ();
    result.reason="INITIAL_GUESS_TOO_FAR";
    if(!estimate.matrix().allFinite()||correction.translation().norm()>8||
       std::acos(std::clamp(gravity.z(),-1.,1.))>.05236||
       std::abs(std::atan2(correction.linear()(1,0),correction.linear()(0,0)))>.5236)return result;
    // Reuse exactly the fine-stage samples for validation, rather than
    // voxelizing both clouds a second time on every localization check.
    const auto &from=fine_source,&to=fine_target;
    Cloud aligned;
    auto normals=pcl::PointCloud<pcl::Normal>::Ptr(new pcl::PointCloud<pcl::Normal>);
    pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> estimator;estimator.setInputCloud(to);estimator.setKSearch(15);estimator.compute(*normals);
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(to);
    const auto registrationLoss=[&](const Pose &pose) {
        double loss=0;std::vector<int> ids(1);std::vector<float> distances(1);
        for(const auto &p:*from) {
            const Eigen::Vector3d q=pose*p.getVector3fMap().cast<double>();
            loss+=tree.nearestKSearch(pcl::PointXYZ(q.x(),q.y(),q.z()),1,ids,distances)?std::min(.25,double(distances[0])):.25;
        }
        return loss/from->size();
    };
    double previous_loss=registrationLoss(estimate);
    // Remove the angular alias left by point-to-point ICP on voxel lattices.
    // Refine only XYZ/yaw against planar neighborhoods, never roll or pitch.
    for(int iteration=0;iteration<10;++iteration) {
        pcl::transformPointCloud(*from,aligned,estimate.matrix().cast<float>());
        const Eigen::Vector3d pivot=estimate*center;
        Eigen::Matrix4d h=Eigen::Matrix4d::Zero();Eigen::Vector4d gradient=Eigen::Vector4d::Zero();
        std::vector<int> ids(1);std::vector<float> distances(1);size_t count=0;
        for(const auto &p:aligned)if(tree.nearestKSearch(p,1,ids,distances)&&distances[0]<.25f) {
            const auto &normal=normals->at(ids[0]);Eigen::Vector3d n(normal.normal_x,normal.normal_y,normal.normal_z);
            if(!n.allFinite()||n.norm()<.5||!std::isfinite(normal.curvature)||normal.curvature>.05)continue;
            n.normalize();const Eigen::Vector3d point=p.getVector3fMap().cast<double>();
            Eigen::Vector4d j;j<<n,(point-pivot).cross(n).z()/10.;
            const double r=n.dot(point-to->at(ids[0]).getVector3fMap().cast<double>());
            h+=j*j.transpose();gradient+=j*r;++count;
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> e(h);
        // A small, unrepresentative planar subset must not steer the fit away
        // from most returns in a sparse/noisy archived map.
        if(count<std::max(size_t(200),size_t(std::ceil(.65*from->size())))||e.info()!=Eigen::Success||
           e.eigenvalues().minCoeff()<.001*e.eigenvalues().maxCoeff())break;
        Eigen::Vector4d step=-h.ldlt().solve(gradient);if(!step.allFinite())break;
        if(step.head<3>().norm()>.15)step.head<3>()*=.15/step.head<3>().norm();
        const double yaw=std::clamp(step[3]/10.,-.01,.01);
        bool improved=false;
        for(double fraction:{1.,.5,.25,.125}) {
            Pose update=Pose::Identity();update.linear()=Eigen::AngleAxisd(fraction*yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
            update.translation()=pivot-update.linear()*pivot+fraction*step.head<3>();
            const Pose candidate=update*estimate;const double loss=registrationLoss(candidate);
            if(loss<previous_loss-1e-9){estimate=candidate;previous_loss=loss;improved=true;break;}
        }
        if(!improved)break;
        if(step.head<3>().norm()<1e-5&&std::abs(yaw)<1e-6)break;
    }
    result.scene_from_ego=estimate;
    const Pose refined_correction=guess.inverse()*estimate;
    if(refined_correction.translation().norm()>8||
       std::abs(std::atan2(refined_correction.linear()(1,0),refined_correction.linear()(0,0)))>.5236)return result;
    pcl::transformPointCloud(*from,aligned,estimate.matrix().cast<float>());
    Eigen::Matrix4d information=Eigen::Matrix4d::Zero();double squared=0;size_t matched=0;
    std::vector<int> ids(1);std::vector<float> distances(1);
    for(const auto &p:aligned)if(tree.nearestKSearch(p,1,ids,distances)&&distances[0]<.25f) {
        const auto &normal=normals->points[ids[0]];Eigen::Vector3d n(normal.normal_x,normal.normal_y,normal.normal_z);
        if(!n.allFinite()||n.norm()<.5)continue;
        const Eigen::Vector3d q=p.getVector3fMap().cast<double>()-predicted;
        Eigen::Vector4d jacobian;jacobian<<n,q.cross(n).z()/10.;
        information+=jacobian*jacobian.transpose();squared+=distances[0];++matched;
    }
    result.overlap=double(matched)/from->size();
    result.raw_overlap=result.overlap*result.coverage_fraction;
    result.rms=matched?std::sqrt(squared/matched):1e9;
    result.euclidean_rms=result.rms;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eigen(information);
    if(eigen.info()==Eigen::Success&&eigen.eigenvalues().maxCoeff()>0)
        result.geometry=eigen.eigenvalues().minCoeff()/eigen.eigenvalues().maxCoeff();
    result.reason=result.overlap<.65?"LOW_OVERLAP":result.rms>.25?"HIGH_RESIDUAL":
        result.geometry<.001?"DEGENERATE_GEOMETRY":"MATCH_OK";
    result.accepted=result.reason=="MATCH_OK";return result;
}

Match verifyCloud(const Cloud::ConstPtr &source,const Cloud::ConstPtr &map,
                  const Pose &frozen,const Eigen::Vector3d &center,const SceneCoverage *coverage) {
    Match result;result.metric="fixed_surface";result.scene_from_ego=frozen;
    result.reason="INSUFFICIENT_POINTS";
    if(!frozen.matrix().allFinite()||!center.allFinite()||!source||!map)return result;
    auto local=Cloud::Ptr(new Cloud),target=Cloud::Ptr(new Cloud);
    const Eigen::Vector3d pivot=frozen*center;
    for(const auto &p:*source)if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&
        (p.getVector3fMap().cast<double>()-center).norm()<32)local->push_back(p);
    for(const auto &p:*map)if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&
        (p.getVector3fMap().cast<double>()-pivot).norm()<42)target->push_back(p);
    if(coverage) {
        const size_t total=local->size();
        auto supported=Cloud::Ptr(new Cloud);
        for(const auto &p:*local) {
            const Eigen::Vector3d point=frozen*p.getVector3fMap().cast<double>();
            if(coverage->contains(point))supported->push_back(p);
        }
        result.coverage_fraction=total?double(supported->size())/total:0.;
        result.reason="SCENE_LOW_HISTORICAL_COVERAGE";
        if(result.coverage_fraction<.35||supported->size()<300)return result;
        local=supported;
    }
    if(local->size()<300||target->size()<300)return result;
    auto from=Store::downsample(local,.3,12000),to=Store::downsample(target,.3,120000);
    if(from->size()<200||to->size()<200)return result;
    result.surface_sample_points=from->size();
    auto normals=pcl::PointCloud<pcl::Normal>::Ptr(new pcl::PointCloud<pcl::Normal>);
    pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> estimator;
    // The archived map is voxelized and locally noisy. Estimate structural
    // planes over a neighborhood, rather than normals of individual voxels.
    estimator.setInputCloud(to);estimator.setKSearch(120);estimator.compute(*normals);
    auto source_normals=pcl::PointCloud<pcl::Normal>::Ptr(new pcl::PointCloud<pcl::Normal>);
    estimator.setInputCloud(from);estimator.compute(*source_normals);
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(to);
    Eigen::Matrix4d information=Eigen::Matrix4d::Zero();
    Eigen::Vector4d gradient=Eigen::Vector4d::Zero();
    Eigen::Matrix3d observed=Eigen::Matrix3d::Zero(),supported=Eigen::Matrix3d::Zero();
    double squared_surface=0,squared_euclidean=0;size_t matched=0,covered=0;
    std::vector<int> ids(1);std::vector<float> distances(1);
    for(size_t i=0;i<from->size();++i) {
        const auto &p=from->at(i);
        const auto &source_normal=source_normals->at(i);
        Eigen::Vector3d source_n(source_normal.normal_x,source_normal.normal_y,source_normal.normal_z);
        const bool source_valid=source_n.allFinite()&&source_n.norm()>=.5&&
            std::isfinite(source_normal.curvature)&&source_normal.curvature<=.1;
        if(source_valid){
            ++result.valid_source_normals;
            source_n=frozen.linear()*source_n;source_n.normalize();
            observed+=source_n*source_n.transpose();
        }
        const Eigen::Vector3d point=frozen*p.getVector3fMap().cast<double>();
        if(!tree.nearestKSearch(pcl::PointXYZ(point.x(),point.y(),point.z()),1,ids,distances)||distances[0]>=.25f)continue;
        ++covered;++result.near_map_points;squared_euclidean+=distances[0];
        if(source_valid)supported+=source_n*source_n.transpose();
        const auto &normal=normals->at(ids[0]);Eigen::Vector3d n(normal.normal_x,normal.normal_y,normal.normal_z);
        // Curved/edge neighborhoods cannot provide a reliable plane normal.
        if(!n.allFinite()||n.norm()<.5||!std::isfinite(normal.curvature)||normal.curvature>.1)continue;
        ++result.valid_target_normals;
        if(!source_valid)continue;
        n.normalize();
        // A floor return beside a wall is not a wall observation. Without
        // matching surface directions, corners can fake a constrained axis.
        if(std::abs(source_n.dot(n))<.95)continue;
        ++result.aligned_surface_normals;
        const Eigen::Vector3d nearest=to->at(ids[0]).getVector3fMap().cast<double>();
        const double residual=n.dot(point-nearest);
        Eigen::Vector4d jacobian;jacobian<<n,(point-pivot).cross(n).z()/10.;
        information+=jacobian*jacobian.transpose();gradient+=jacobian*residual;
        squared_surface+=residual*residual;++matched;++result.matched_surface_points;
    }
    result.overlap=double(covered)/from->size();
    result.raw_overlap=result.overlap*result.coverage_fraction;
    result.surface_support=double(matched)/from->size();
    result.rms=matched?std::sqrt(squared_surface/matched):1e9;
    result.euclidean_rms=covered?std::sqrt(squared_euclidean/covered):1e9;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eigen(information);
    if(eigen.info()==Eigen::Success&&eigen.eigenvalues().maxCoeff()>0)
        result.geometry=eigen.eigenvalues().minCoeff()/eigen.eigenvalues().maxCoeff();
    // Overall overlap alone lets a dominant floor hide a missing wall axis.
    // Require coverage in every observed normal direction, independent of
    // map rotation and of how densely any one surface was scanned.
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> observable(observed);
    bool constrained=observable.info()==Eigen::Success&&observable.eigenvalues().maxCoeff()>0&&
        observable.eigenvalues().minCoeff()>=.001*observable.eigenvalues().maxCoeff();
    if(constrained) {
        Eigen::GeneralizedSelfAdjointEigenSolver<Eigen::Matrix3d> directional(supported,observed);
        constrained=directional.info()==Eigen::Success&&directional.eigenvalues().allFinite();
        if(constrained)result.directional_overlap=std::clamp(directional.eigenvalues().minCoeff(),0.,1.);
    }
    result.reason=result.overlap<.65?"LOW_OVERLAP":matched<200||result.surface_support<.05?"INSUFFICIENT_SURFACE_SUPPORT":result.rms>.25?"HIGH_SURFACE_RESIDUAL":
        !constrained||result.geometry<.001?"DEGENERATE_GEOMETRY":result.directional_overlap<.4?"LOW_DIRECTIONAL_OVERLAP":"MATCH_OK";
    if(result.reason!="MATCH_OK")return result;
    // Diagnose a local translation/yaw correction around the vehicle, rather
    // than comparing two arbitrary map-origin translations. Do NOT apply it.
    const Eigen::Vector4d correction=-information.ldlt().solve(gradient);
    result.correction_m=correction.head<3>().norm();result.correction_rad=std::abs(correction[3]/10.);
    if(!correction.allFinite()||result.correction_m>.25||result.correction_rad>.035) {
        result.reason="SURFACE_POSE_INCONSISTENT";return result;
    }
    result.accepted=true;return result;
}

Match recoverCloud(const Cloud::ConstPtr &source,const Cloud::ConstPtr &map,
                   const Pose &previous,const Eigen::Vector3d &center,const SceneCoverage *coverage) {
    const auto fit=registerCloud(source,map,previous,center,coverage);
    if(fit.reason!="MATCH_OK"&&fit.reason!="HIGH_RESIDUAL")return fit;
    auto checked=verifyCloud(source,map,fit.scene_from_ego,center,coverage);checked.metric="recovered_surface";
    const double displacement=(fit.scene_from_ego*center-previous*center).norm();
    const double angle=Eigen::AngleAxisd(previous.linear().transpose()*fit.scene_from_ego.linear()).angle();
    if(displacement>2.||angle>.05236) {checked.accepted=false;checked.reason="RECOVERY_OUTSIDE_LOCAL_ENVELOPE";}
    return checked;
}
}
