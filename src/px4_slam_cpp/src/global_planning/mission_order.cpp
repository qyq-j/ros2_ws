#include <px4_slam_cpp/mission_order.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>

namespace inspection_scene {
namespace {
using Costs=std::vector<std::vector<double>>;
double tourLength(const Costs &costs,const std::vector<size_t> &order) {
    double total=0;size_t previous=0;
    for(size_t point:order){total+=costs[previous][point+1];previous=point+1;}
    return total+costs[previous][0];
}
MissionVisitOrder fastMissionOrder(const Costs &costs,double timeout_s) {
    using Clock=std::chrono::steady_clock;
    if(!std::isfinite(timeout_s)||timeout_s<.01||timeout_s>60)
        throw std::invalid_argument("mission_order_timeout_s must be between 0.01 and 60");
    const size_t n=costs.size()-1;
    for(size_t i=0;i<costs.size();++i)for(size_t j=0;j<costs.size();++j)
        if(!std::isfinite(costs[i][j])||std::abs(costs[i][j]-costs[j][i])>1e-9)
            throw std::invalid_argument("Fast mission ordering requires finite symmetric checked route costs");
    const auto deadline=Clock::now()+std::chrono::duration<double>(timeout_s);
    MissionVisitOrder result;result.method="multistart_2opt";
    result.indices.resize(n);std::iota(result.indices.begin(),result.indices.end(),size_t{0});
    result.length_m=result.recorded_length_m=tourLength(costs,result.indices);
    auto improve=[&](std::vector<size_t> order) {
        // Best-improvement 2-opt keeps home fixed at both ends. Only evaluated
        // symmetric route lengths are used; reversing a sub-tour is collision-safe.
        for(size_t sweep=0;sweep<200&&Clock::now()<deadline;++sweep) {
            double best_delta=-1e-9;size_t first=0,last=0;
            for(size_t i=0;i+1<n;++i)for(size_t j=i+1;j<n;++j) {
                const size_t a=i?order[i-1]+1:0,b=order[i]+1,c=order[j]+1,d=j+1<n?order[j+1]+1:0;
                const double delta=costs[a][c]+costs[b][d]-costs[a][b]-costs[c][d];
                if(delta<best_delta){best_delta=delta;first=i;last=j;}
            }
            if(best_delta>=-1e-9)break;
            std::reverse(order.begin()+first,order.begin()+last+1);
        }
        const double length=tourLength(costs,order);
        if(length<result.length_m-1e-9){result.indices=std::move(order);result.length_m=length;}
    };
    improve(result.indices); // The original order is always a valid upper bound.
    for(size_t first=0;first<n&&Clock::now()<deadline;++first) {
        std::vector<size_t> order{first};std::vector<bool> used(n,false);used[first]=true;
        while(order.size()<n) {
            size_t next=n;double nearest=std::numeric_limits<double>::infinity();
            for(size_t candidate=0;candidate<n;++candidate)if(!used[candidate]) {
                const double length=costs[order.back()+1][candidate+1];
                if(length<nearest){nearest=length;next=candidate;}
            }
            order.push_back(next);used[next]=true;
        }
        improve(std::move(order));
    }
    return result;
}
}
MissionVisitOrder optimizeMissionOrder(const std::vector<std::vector<double>> &costs,size_t max_points,double timeout_s) {
    if(max_points==0||max_points>maximum_mission_order_points)
        throw std::invalid_argument("mission_order_max_points must be between 1 and 50");
    if(costs.empty())throw std::invalid_argument("Mission cost matrix must contain home");
    const size_t n=costs.size()-1;
    if(n>max_points)throw std::runtime_error("Mission supports at most "+std::to_string(max_points)+
        " task points; reduce the task or raise mission_order_max_points (maximum 50)");
    for(size_t i=0;i<costs.size();++i) {
        if(costs[i].size()!=costs.size())throw std::invalid_argument("Mission cost matrix must be square");
        for(double cost:costs[i])if(std::isnan(cost)||cost<0)
            throw std::invalid_argument("Mission costs must be nonnegative distances or positive infinity");
        if(costs[i][i]!=0)throw std::invalid_argument("Mission self cost must be zero");
    }
    MissionVisitOrder result;result.method="held_karp";result.optimal=true;
    if(n==0)return result;
    if(n>dynamic_programming_mission_points)return fastMissionOrder(costs,timeout_s);
    const double infinity=std::numeric_limits<double>::infinity();
    const size_t states=size_t{1}<<n;
    std::vector<double> distance(states*n,infinity);
    std::vector<int8_t> parent(states*n,-1);
    for(size_t i=0;i<n;++i)distance[(size_t{1}<<i)*n+i]=costs[0][i+1];
    // Held-Karp: each state visits exactly mask and ends at last.
    for(size_t mask=1;mask<states;++mask)for(size_t last=0;last<n;++last) {
        if(!(mask&(size_t{1}<<last)))continue;
        const double prefix=distance[mask*n+last];
        if(!std::isfinite(prefix))continue;
        for(size_t next=0;next<n;++next) {
            if(mask&(size_t{1}<<next))continue;
            const size_t target=(mask|(size_t{1}<<next))*n+next;
            const double candidate=prefix+costs[last+1][next+1];
            if(candidate<distance[target]){distance[target]=candidate;parent[target]=static_cast<int8_t>(last);}
        }
    }
    size_t end=0;double optimum=infinity;
    for(size_t i=0;i<n;++i) {
        const double candidate=distance[(states-1)*n+i]+costs[i+1][0];
        if(candidate<optimum){optimum=candidate;end=i;}
    }
    if(!std::isfinite(optimum))throw std::runtime_error("No closed mission route visits every task and returns home");
    result.indices.resize(n);std::iota(result.indices.begin(),result.indices.end(),size_t{0});
    result.recorded_length_m=tourLength(costs,result.indices);
    // Preserve the original task order when it is already a minimum tour.
    if(result.recorded_length_m<=optimum+1e-9)result.length_m=result.recorded_length_m;
    else {
        result.indices.clear();
        for(size_t mask=states-1;mask;) {
            result.indices.push_back(end);const auto previous=parent[mask*n+end];mask^=size_t{1}<<end;
            if(mask)end=static_cast<size_t>(previous);
        }
        std::reverse(result.indices.begin(),result.indices.end());result.length_m=optimum;
    }
    return result;
}
}
