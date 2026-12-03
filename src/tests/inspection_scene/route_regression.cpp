#include <px4_slam_cpp/scene_route.hpp>
#include <ego_planner/route_reference.hpp>
#include <cassert>
#include <iostream>
using namespace inspection_scene;
static double denseClearance(const Cloud::ConstPtr &map,const std::vector<Eigen::Vector3d> &route) {
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(map);
    double minimum=1e9;std::vector<int> ids(1);std::vector<float> squared(1);
    for(size_t k=1;k<route.size();++k) {
        const int count=std::max(1,int(std::ceil((route[k]-route[k-1]).norm()/.02)));
        for(int j=0;j<=count;++j) {
            const Eigen::Vector3d p=route[k-1]+(route[k]-route[k-1])*(double(j)/count);
            assert(tree.nearestKSearch(pcl::PointXYZ(p.x(),p.y(),p.z()),1,ids,squared)==1);
            minimum=std::min(minimum,std::sqrt(double(squared[0])));
        }
    }
    return minimum;
}
int main() {
    auto cloud=Cloud::Ptr(new Cloud);
    for(int x=-40;x<=40;++x)for(int y=-30;y<=30;++y)cloud->emplace_back(x*.25,y*.25,0);
    // A tall wall blocks the direct route. The checked global route must go
    // around an end, rather than cutting its corners or clearing above the map.
    for(int y=-12;y<=12;++y)for(int z=0;z<=32;++z)cloud->emplace_back(0,y*.25,z*.25);
    RoutePlanner planner(cloud,.5,1.,0.);
    const Eigen::Vector3d start(-7,0,2),goal(7,0,2);
    assert(!planner.segmentFree(start,goal));
    RouteSearchStats statistics;
    const auto route=planner.plan(start,goal,&statistics);
    assert(route.size()>2&&(route.front()-start).norm()<1e-9&&(route.back()-goal).norm()<1e-9);
    for(size_t i=1;i<route.size();++i)assert(planner.segmentFree(route[i-1],route[i]));
    assert(statistics.expanded>0&&statistics.discovered>=statistics.expanded&&statistics.elapsed_s<5.0);
    assert(denseClearance(cloud,route)>=1.-1e-5);
    bool lateral=false;for(const auto &p:route)lateral|=std::abs(p.y())>=4.;assert(lateral);
    std::cout<<"PASS global map A*: blocked direct segment, lateral detour, collision-checked shortcuts\n";
    bool rejected=false;try{planner.plan({0,0,2},goal);}catch(const std::exception&){rejected=true;}assert(rejected);
    RoutePlanner direct(cloud,.5,1.,0.);assert(direct.plan({-8,5,2},{8,5,2}).size()==2);
    rejected=false;try{RoutePlanner invalid(cloud,.5,.1);}catch(const std::exception&){rejected=true;}assert(rejected);
    std::cout<<"PASS occupied endpoints rejected and clear route remains direct\n";
    const std::vector<Eigen::Vector3d> tasks{goal,{-7,5,2},{7,5,2}};
    size_t completed_pairs=0;
    const auto mission=planner.planMission(start,tasks,18,
        [&](size_t completed,size_t total,const RouteSearchStats &){assert(total==6);completed_pairs=completed;});
    assert(completed_pairs==6&&mission.legs.size()==tasks.size()+1);
    assert(mission.visit.length_m<mission.visit.recorded_length_m-1);
    Eigen::Vector3d previous=start;double total_length=0;
    for(size_t i=0;i<mission.legs.size();++i) {
        const auto &leg=mission.legs[i];
        const Eigen::Vector3d expected=i<tasks.size()?tasks.at(mission.visit.indices.at(i)):start;
        assert((leg.front()-previous).norm()<1e-9&&(leg.back()-expected).norm()<1e-9);
        assert(denseClearance(cloud,leg)>=1.-1e-5);
        for(size_t j=1;j<leg.size();++j){assert(planner.segmentFree(leg[j-1],leg[j]));total_length+=(leg[j]-leg[j-1]).norm();}
        previous=expected;
    }
    assert(std::abs(total_length-mission.visit.length_m)<1e-8);
    bool oversized=false;try{planner.planMission(start,tasks,2);}catch(const std::exception&){oversized=true;}assert(oversized);
    std::cout<<"PASS shortest task tour uses checked A* detour lengths, preserves task IDs and closes at home; every chosen leg independently clearance-checked\n";
    auto sealed=Cloud::Ptr(new Cloud(*cloud));
    for(float a=-2;a<=2;a+=.25)for(float z=0;z<=4;z+=.25) {
        sealed->emplace_back(-6,a,z);sealed->emplace_back(-2,a,z);
        sealed->emplace_back(a-4,-2,z);sealed->emplace_back(a-4,2,z);
    }
    for(float x=-6;x<=-2;x+=.25)for(float y=-2;y<=2;y+=.25)sealed->emplace_back(x,y,4);
    RoutePlanner enclosure(sealed,.5,.8,0.);rejected=false;
    try{enclosure.plan({-4,0,2},{7,0,2});}catch(const std::exception &e) {
        rejected=std::string(e.what()).find("No collision-free global route")!=std::string::npos;
    }
    assert(rejected);
    auto thin=Cloud::Ptr(new Cloud);
    for(int x=-20;x<=20;++x)for(int y=-20;y<=20;++y)thin->emplace_back(x*.25,y*.25,0);
    thin->emplace_back(0,0,2);
    RoutePlanner pole(thin,.5,.8,3.);
    assert(!pole.segmentFree({-3,0,2},{3,0,2}));
    assert(!pole.segmentFree({-1,-1,2},{1,1,2}));
    const auto around=pole.plan({-3,0,2},{3,0,2});
    assert(denseClearance(thin,around)>=.8-1e-5);
    std::cout<<"PASS cached search/visibility connectors retain dense clearance; diagonal thin obstacle and sealed enclosure cannot be bypassed\n";
    ego_planner::RouteReference reference;
    std::vector<Eigen::Vector3d> hairpin{{0,0,2},{10,0,2},{10,1,2},{0,1,2}};
    assert(reference.assign(hairpin));
    auto prefix=reference.prefix({0,1,2},5.,[](const auto&){return true;});
    assert(reference.progress()<.2&&prefix.back().x()<=5.1); // nearby terminal cannot steal progress
    prefix=reference.prefix({9,0,2},5.,[](const auto&){return true;});
    const double progress=reference.progress();assert(progress>=8.9&&progress<=9.1);
    bool corner1=false,corner2=false;
    for(const auto &p:prefix){corner1|=(p-hairpin[1]).norm()<1e-8;corner2|=(p-hairpin[2]).norm()<1e-8;}
    assert(corner1&&corner2);
    assert(!reference.assign(hairpin)&&reference.progress()==progress);
    reference.prefix({1,0,2},3.,[](const auto&){return true;});assert(reference.progress()>=progress);
    auto invalid=hairpin;invalid.back().x()=NAN;assert(!reference.assign(invalid)&&reference.matches(hairpin.back()));
    std::cout<<"PASS EGO reference: monotonic bounded progress, every corner retained, heartbeat does not restart route\n";
}
