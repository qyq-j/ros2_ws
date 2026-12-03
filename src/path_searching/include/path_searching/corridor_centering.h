#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace ego_guidance
{
// A bounded XY preference, separate from physical inflation and collision checks.
// Snapshot these references once per solver invocation, not in every L-BFGS step.
struct CorridorCentering
{
    struct Options {
        double probe_range=5.0;
        double preferred_clearance=1.5;
        double sample_step=.125;
        double max_shift=1.5;
    };
    struct Reference {
        Eigen::Vector3d point=Eigen::Vector3d::Zero();
        Eigen::Vector3d normal=Eigen::Vector3d::Zero();
        double strength=0;
        bool valid=false;
    };

    template<class Occupancy>
    static Reference reference(const Eigen::Vector3d &p,const Eigen::Vector3d &tangent,
                               const Options &options,const Occupancy &occupancy,
                               std::chrono::steady_clock::time_point deadline)
    {
        Reference result;
        if(!p.allFinite()||!tangent.allFinite()||tangent.head<2>().norm()<.1||
           occupancy(p)!=0||std::chrono::steady_clock::now()>=deadline)return result;
        const Eigen::Vector3d n=Eigen::Vector3d(-tangent.y(),tangent.x(),0).normalized();
        const auto probe=[&](double sign) {
            for(double d=options.sample_step;d<=options.probe_range+1e-9;d+=options.sample_step) {
                if(std::chrono::steady_clock::now()>=deadline)break;
                const int state=occupancy(p+sign*d*n);
                if(state<0)break; // Unknown/map boundary is not an observed wall.
                if(state>0)return std::max(0.0,d-.5*options.sample_step);
            }
            return std::numeric_limits<double>::quiet_NaN();
        };
        const double left=probe(1),right=probe(-1);
        double shift=0;
        if(std::isfinite(left)&&std::isfinite(right)) {shift=.5*(left-right);result.strength=1;}
        else if(std::isfinite(left)) {shift=-std::max(0.0,options.preferred_clearance-left);result.strength=.25;}
        else if(std::isfinite(right)) {shift=std::max(0.0,options.preferred_clearance-right);result.strength=.25;}
        else return result;
        shift=std::clamp(shift,-options.max_shift,options.max_shift);
        for(double d=0;d<=std::fabs(shift)+options.sample_step;d+=options.sample_step) {
            if(std::chrono::steady_clock::now()>=deadline ||
               occupancy(p+std::copysign(std::min(d,std::fabs(shift)),shift)*n)!=0)return result;
        }
        result.point=p+shift*n;result.normal=n;result.valid=true;
        return result;
    }
};
} // namespace ego_guidance
