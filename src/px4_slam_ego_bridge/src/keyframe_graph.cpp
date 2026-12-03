#include <px4_slam_ego_bridge/keyframe_graph.hpp>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <cmath>

namespace px4_slam_ego_bridge {
Eigen::Vector3d KeyframeGraph::rotationLog(const Eigen::Matrix3d &rotation) {
    const Eigen::AngleAxisd angle(rotation);return angle.axis()*angle.angle();
}
Pose3 KeyframeGraph::perturb(Pose3 pose,const Vector6 &delta) {
    pose.translation()+=delta.head<3>();
    const double angle=delta.tail<3>().norm();
    if(angle>1e-12)pose.linear()=pose.linear()*Eigen::AngleAxisd(angle,delta.tail<3>()/angle).toRotationMatrix();
    return pose;
}
Vector6 KeyframeGraph::residual(const GraphEdge &edge,const std::vector<GraphFrame> &frames) {
    const Pose3 error=edge.relative.inverse()*frames[edge.first].pose.inverse()*frames[edge.second].pose;
    Vector6 r;r<<error.translation(),rotationLog(error.linear());return r.cwiseQuotient(edge.sigma);
}
namespace {
double robustCost(double norm) {return norm<=2.5?.5*norm*norm:2.5*(norm-1.25);}
}
double KeyframeGraph::cost() const {
    double result=0;
    for(const auto &edge:edges)result+=robustCost(residual(edge,frames).norm());
    for(const auto &frame:frames) {
        if(frame.reference)result+=robustCost((frame.pose.translation()-*frame.reference).cwiseQuotient(frame.variance.cwiseSqrt()).norm());
        result+=robustCost(((frame.pose.linear().col(2)-frame.native.linear().col(2))/.08).norm());
    }
    return result;
}
bool KeyframeGraph::optimize(int iterations) {
    if(frames.empty())return false;
    const size_t first=std::max<size_t>(1,frames.size()>window?frames.size()-window:1);
    const int variables=static_cast<int>(frames.size()-first)*6;
    if(variables<=0)return true;
    const auto original=frames;double current=cost();
    for(int iteration=0;iteration<iterations;++iteration) {
        std::vector<Eigen::Triplet<double>> coefficients;
        Eigen::VectorXd gradient=Eigen::VectorXd::Zero(variables);
        const auto add=[&](const std::vector<size_t> &ids,const Eigen::MatrixXd &jacobian,const Eigen::VectorXd &r) {
            const double weight=std::min(1.,2.5/std::max(1e-12,r.norm()));
            const Eigen::MatrixXd h=weight*jacobian.transpose()*jacobian;
            const Eigen::VectorXd g=weight*jacobian.transpose()*r;
            for(size_t a=0;a<ids.size();++a)if(ids[a]>=first) {
                const int ia=static_cast<int>(ids[a]-first)*6;
                gradient.segment<6>(ia)+=g.segment<6>(a*6);
                for(size_t b=0;b<ids.size();++b)if(ids[b]>=first) {
                    const int ib=static_cast<int>(ids[b]-first)*6;
                    for(int x=0;x<6;++x)for(int y=0;y<6;++y)
                        coefficients.emplace_back(ia+x,ib+y,h(a*6+x,b*6+y));
                }
            }
        };
        for(const auto &edge:edges) {
            if(edge.first<first&&edge.second<first)continue;
            const Vector6 r=residual(edge,frames);Eigen::Matrix<double,6,12> j;
            for(int side=0;side<2;++side) {
                const size_t index=side?edge.second:edge.first;const Pose3 old=frames[index].pose;
                for(int axis=0;axis<6;++axis) {
                    Vector6 d=Vector6::Zero();d[axis]=1e-5;
                    frames[index].pose=perturb(old,d);j.col(side*6+axis)=(residual(edge,frames)-r)/1e-5;
                }
                frames[index].pose=old;
            }
            add({edge.first,edge.second},j,r);
        }
        for(size_t i=first;i<frames.size();++i) {
            if(frames[i].reference) {
                const Eigen::Vector3d root=frames[i].variance.cwiseSqrt().cwiseInverse();
                Eigen::Matrix<double,3,6> j=Eigen::Matrix<double,3,6>::Zero();j.leftCols<3>()=root.asDiagonal();
                add({i},j,root.asDiagonal()*(frames[i].pose.translation()-*frames[i].reference));
            }
            // The gravity-aligned frontend supplies a roll/pitch prior. Yaw is
            // left to relative geometry, position factors and verified loops.
            Eigen::Matrix<double,3,6> j=Eigen::Matrix<double,3,6>::Zero();
            const Eigen::Vector3d up=frames[i].native.linear().col(2);
            const auto gravityError=[&](const Pose3 &pose)->Eigen::Vector3d {return Eigen::Vector3d(pose.linear().col(2)-up)/.08;};
            const Eigen::Vector3d r=gravityError(frames[i].pose);
            for(int axis=3;axis<6;++axis) {Vector6 d=Vector6::Zero();d[axis]=1e-5;j.col(axis)=(gravityError(perturb(frames[i].pose,d))-r)/1e-5;}
            add({i},j,r);
        }
        for(int i=0;i<variables;++i)coefficients.emplace_back(i,i,1e-5);
        Eigen::SparseMatrix<double> hessian(variables,variables);hessian.setFromTriplets(coefficients.begin(),coefficients.end());
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;solver.compute(hessian);
        if(solver.info()!=Eigen::Success) {frames=original;return false;}
        const Eigen::VectorXd delta=solver.solve(-gradient);
        if(!delta.allFinite()) {frames=original;return false;}
        const auto before=frames;bool improved=false;
        for(double scale=1;scale>=.0625;scale*=.5) {
            frames=before;
            for(size_t i=first;i<frames.size();++i) {
                Vector6 d=delta.segment<6>((i-first)*6)*scale;
                if(d.head<3>().norm()>.5)d.head<3>()*=.5/d.head<3>().norm();
                if(d.tail<3>().norm()>.1)d.tail<3>()*=.1/d.tail<3>().norm();
                frames[i].pose=perturb(frames[i].pose,d);
            }
            const double candidate=cost();
            if(std::isfinite(candidate)&&candidate<=current+1e-9) {current=candidate;improved=true;break;}
        }
        if(!improved) {frames=before;break;}
        if(delta.norm()<1e-5)break;
    }
    for(size_t i=first;i<frames.size();++i)if(!frames[i].pose.matrix().allFinite()||
        (frames[i].pose.translation()-original[i].pose.translation()).norm()>3||
        rotationLog(original[i].pose.linear().transpose()*frames[i].pose.linear()).norm()>.35) {
        frames=original;return false;
    }
    return true;
}
} // namespace px4_slam_ego_bridge
