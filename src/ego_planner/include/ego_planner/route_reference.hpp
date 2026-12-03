#pragma once
#include <Eigen/Core>
#include <vector>
#include <algorithm>
#include <cmath>
#include <functional>

namespace ego_planner {
// Progress is monotonic, and projection searches only a bounded forward arc.
// Crossings/hairpins cannot jump to an arbitrarily distant part of a route.
class RouteReference {
    std::vector<Eigen::Vector3d> points_;
    std::vector<double> arc_;
    double progress_=0;
public:
    bool assign(const std::vector<Eigen::Vector3d> &points,bool preserve_progress=false) {
        if(points.size()<2||points.size()>10000)return false;
        double length=0;
        for(size_t i=0;i<points.size();++i) {
            if(!points[i].allFinite())return false;
            if(i)length+=(points[i]-points[i-1]).norm();
        }
        if(length<.01||length>5000)return false;
        if(points.size()==points_.size()) {
            bool same=true;for(size_t i=0;i<points.size();++i)if((points[i]-points_[i]).norm()>.001){same=false;break;}
            if(same)return false;
        }
        const double previous_progress=progress_;
        // Only a rigid coordinate revision may preserve the current arc index.
        bool rigid=preserve_progress&&points.size()==points_.size();
        for(size_t i=1;rigid&&i<points.size();++i)
            rigid=std::abs((points[i]-points[i-1]).norm()-(points_[i]-points_[i-1]).norm())<.01;
        points_=points;arc_={0};progress_=rigid?std::min(previous_progress,length):0;
        for(size_t i=1;i<points_.size();++i)arc_.push_back(arc_.back()+(points_[i]-points_[i-1]).norm());
        return true;
    }
    bool matches(const Eigen::Vector3d &goal)const{return !points_.empty()&&(points_.back()-goal).norm()<.05;}
    double progress()const{return progress_;}
    Eigen::Vector3d at(double s)const {
        s=std::clamp(s,0.,arc_.back());
        const auto index=std::upper_bound(arc_.begin(),arc_.end(),s)-arc_.begin();
        if(index>=long(points_.size()))return points_.back();
        const size_t i=std::max<long>(1,index);
        const double length=arc_[i]-arc_[i-1];
        return points_[i-1]+(points_[i]-points_[i-1])*(length>1e-8?(s-arc_[i-1])/length:0.);
    }
    std::vector<Eigen::Vector3d> prefix(const Eigen::Vector3d &start,double horizon,
                                       const std::function<bool(const Eigen::Vector3d&)> &inside) {
        if(points_.empty()||!start.allFinite()||horizon<=0)return {};
        double best=progress_,distance=1e100;
        const double bound=std::min(arc_.back(),progress_+10.);
        for(double s=progress_;;s=std::min(bound,s+.1)) {
            const double d=(at(s)-start).squaredNorm();if(d<distance){distance=d;best=s;}
            if(s>=bound)break;
        }
        progress_=best;
        std::vector<Eigen::Vector3d> result{start};
        const double end=std::min(arc_.back(),best+horizon);
        // Retain every polyline corner. Sampling only by distance can cut a
        // narrow obstacle at a sharp A* turn before the local optimizer sees it.
        std::vector<double> samples{best};
        for(double s=best+.2;s<end;s+=.2)samples.push_back(s);
        for(double s:arc_)if(s>best&&s<end)samples.push_back(s);
        samples.push_back(end);std::sort(samples.begin(),samples.end());
        for(double s:samples){const auto p=at(s);if(!inside(p))break;if((p-result.back()).norm()>.001)result.push_back(p);}
        return result;
    }
};
}
