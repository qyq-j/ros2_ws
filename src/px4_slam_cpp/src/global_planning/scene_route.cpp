#include <px4_slam_cpp/scene_route.hpp>
#include <queue>
#include <unordered_map>
#include <array>
#include <chrono>

namespace inspection_scene {
RoutePlanner::RoutePlanner(Cloud::ConstPtr map,double resolution,double clearance,double height_margin)
    :map_(map),resolution_(resolution),clearance_(clearance) {
    if(!map||map->empty()||!std::isfinite(resolution)||resolution<.2||resolution>2||
       !std::isfinite(clearance)||clearance<.5||clearance>5||!std::isfinite(height_margin)||height_margin<0||height_margin>30)
        throw std::invalid_argument("Invalid global route configuration");
    tree_.setInputCloud(map);low_=Eigen::Vector3d::Constant(1e9);high_=-low_;
    for(const auto &p:*map){const auto q=p.getVector3fMap().cast<double>().eval();low_=low_.cwiseMin(q);high_=high_.cwiseMax(q);}
    low_+=Eigen::Vector3d(-1,-1,clearance);high_+=Eigen::Vector3d(1,1,height_margin);
}
double RoutePlanner::distance(const Eigen::Vector3d &p)const {
    std::vector<int> ids(1);std::vector<float> d(1);
    return tree_.nearestKSearch(pcl::PointXYZ(p.x(),p.y(),p.z()),1,ids,d)==1?std::sqrt(d[0]):0;
}
bool RoutePlanner::free(const Eigen::Vector3d &p)const {
    return bounded(p)&&distance(p)>=clearance_;
}
bool RoutePlanner::bounded(const Eigen::Vector3d &p)const {
    return p.allFinite()&&(p.array()>=low_.array()).all()&&(p.array()<=high_.array()).all();
}
bool RoutePlanner::segmentFree(const Eigen::Vector3d &a,const Eigen::Vector3d &b)const {
    if(!bounded(a)||!bounded(b))return false;
    return segmentFreeKnown(a,b,distance(a),distance(b));
}
bool RoutePlanner::segmentFreeKnown(const Eigen::Vector3d &a,const Eigen::Vector3d &b,double da,double db)const {
    const double length=(b-a).norm();
    if(!std::isfinite(length)||length>5000||da<clearance_||db<clearance_)return false;
    if(length<1e-9)return true;
    const double sample=std::min(.15,resolution_*.25);
    double traveled=0;
    while(length-traveled>sample) {
        // Nearest-obstacle distance is 1-Lipschitz. The obstacle-free balls at
        // the two endpoints certify their entire connecting segment when they
        // overlap; open-space grid edges need no repeated interior KD queries.
        if(da+db>=2*clearance_+length-traveled+1e-6)return true;
        // Skip only space certified by this distance query. Near an obstacle,
        // retain the original dense sampling interval (or a smaller last step).
        traveled+=std::min(length-traveled,std::max(sample,.9*(da-clearance_)));
        da=distance(a+(b-a)*(traveled/length));
        if(da<clearance_)return false;
    }
    return true;
}
std::vector<Eigen::Vector3d> RoutePlanner::plan(const Eigen::Vector3d &start,const Eigen::Vector3d &goal,
                                              RouteSearchStats *statistics)const {
    const auto begin=std::chrono::steady_clock::now();
    if(statistics)*statistics={};
    struct Timing {RouteSearchStats *s;std::chrono::steady_clock::time_point t;
        ~Timing(){if(s)s->elapsed_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-t).count();}} timing{statistics,begin};
    if(!free(start)||!free(goal))throw std::runtime_error("Global route endpoint occupied/outside surveyed map envelope");
    if(segmentFree(start,goal))return {start,goal};
    using Key=std::array<int,3>;
    struct Hash {size_t operator()(const Key &v)const{return size_t(v[0])*73856093u^size_t(v[1])*19349663u^size_t(v[2])*83492791u;}};
    struct Cell {double g=1e100,distance=-1;Key parent{};bool closed=false;};
    struct Item {double score,g;Key key;bool operator<(const Item &v)const{return score>v.score;}};
    const auto point=[&](const Key &key){return (start+resolution_*Eigen::Vector3d(key[0],key[1],key[2])).eval();};
    std::unordered_map<Key,Cell,Hash> cells;cells.reserve(16384);std::priority_queue<Item> open;
    const Key first{0,0,0};cells[first].g=0;cells[first].distance=distance(start);
    // A small goal bias avoids a broad 3-D cost wavefront on long return legs.
    // It changes search order only; every edge/connector retains full clearance.
    constexpr double heuristic_weight=1.05;
    const double goal_distance=distance(goal);open.push({heuristic_weight*(goal-start).norm(),0,first});
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    Key finish{};bool found=false;size_t expanded=0;
    while(!open.empty()) {
        const auto item=open.top();open.pop();auto &cell=cells[item.key];
        if(cell.closed||item.g>cell.g+1e-8)continue;
        cell.closed=true;const auto p=point(item.key);const double old_g=cell.g,dp=cell.distance;
        ++expanded;
        if(statistics){statistics->expanded=expanded;statistics->discovered=cells.size();}
        // Connect a visible final corridor without enumerating its entire 3-D
        // lattice. The complete connector is collision-checked with the same
        // clearance as every search edge and final shortcut.
        if(((p-goal).norm()<resolution_*1.8||expanded%32==0)&&segmentFreeKnown(p,goal,dp,goal_distance))
            {finish=item.key;found=true;break;}
        if(cells.size()>300000||std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Global A* search budget exceeded; inspect map or add intermediate inspection points");
        for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z) {
            if(!x&&!y&&!z)continue;
            Key key{item.key[0]+x,item.key[1]+y,item.key[2]+z};const auto q=point(key);
            if(!bounded(q))continue;
            auto &next=cells[key];const double length=(q-p).norm();
            if(next.closed||old_g+length>=next.g)continue;
            if(next.distance<0)next.distance=distance(q);
            if(next.distance<clearance_)continue;
            const double candidate=old_g+length*(1+.15*std::max(0.,2.-next.distance));
            if(candidate>=next.g||!segmentFreeKnown(p,q,dp,next.distance))continue; // includes diagonal corner cutting
            next.g=candidate;next.parent=item.key;open.push({candidate+heuristic_weight*(goal-q).norm(),candidate,key});
        }
    }
    if(!found)throw std::runtime_error("No collision-free global route in the surveyed map envelope");
    std::vector<Eigen::Vector3d> reverse{goal};
    for(Key key=finish;;key=cells.at(key).parent){reverse.push_back(point(key));if(key==first)break;}
    std::reverse(reverse.begin(),reverse.end());
    std::vector<Eigen::Vector3d> result{start};
    for(size_t i=0;i+1<reverse.size();) {
        size_t best=i+1;
        for(size_t j=reverse.size()-1;j>i+1;--j)if(segmentFree(reverse[i],reverse[j])){best=j;break;}
        result.push_back(reverse[best]);i=best;
    }
    return result;
}
MissionRoutes RoutePlanner::planMission(const Eigen::Vector3d &home,const std::vector<Eigen::Vector3d> &points,
    size_t max_points,const std::function<void(size_t,size_t,const RouteSearchStats &)> &progress,
    double timeout_s) const {
    if(points.empty())throw std::invalid_argument("Mission must contain at least one task point");
    if(max_points==0||max_points>maximum_mission_order_points||points.size()>max_points)
        throw std::invalid_argument("Mission exceeds mission_order_max_points (1..50); reduce task points or raise the configured limit");
    using Route=std::vector<Eigen::Vector3d>;
    std::vector<Eigen::Vector3d> vertices{home};vertices.insert(vertices.end(),points.begin(),points.end());
    const size_t count=vertices.size(),pairs=count*(count-1)/2;
    std::vector<std::vector<Route>> paths(count,std::vector<Route>(count));
    std::vector<std::vector<double>> costs(count,std::vector<double>(count,0));
    size_t completed=0;
    for(size_t i=0;i<count;++i)for(size_t j=i+1;j<count;++j) {
        RouteSearchStats statistics;
        try{paths[i][j]=plan(vertices[i],vertices[j],&statistics);}
        catch(const std::exception &e){throw std::runtime_error("mission pair "+std::to_string(i)+" -> "+
            std::to_string(j)+" (0=home): "+e.what());}
        double length=0;const auto &path=paths[i][j];
        for(size_t k=1;k<path.size();++k)length+=(path[k]-path[k-1]).norm();
        costs[i][j]=costs[j][i]=length;
        if(progress)progress(++completed,pairs,statistics);
    }
    MissionRoutes result;result.visit=optimizeMissionOrder(costs,max_points,timeout_s);
    size_t previous=0;
    auto append=[&](size_t next) {
        Route path=paths[std::min(previous,next)][std::max(previous,next)];
        if(previous>next)std::reverse(path.begin(),path.end());
        result.legs.push_back(std::move(path));previous=next;
    };
    for(size_t index:result.visit.indices)append(index+1);
    append(0);
    return result;
}
}
