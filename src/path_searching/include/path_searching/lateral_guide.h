#pragma once

#include <Eigen/Core>
#include <path_searching/corridor_centering.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <queue>
#include <string>
#include <vector>

namespace ego_guidance
{
using Point = Eigen::Vector3d;
using Path = std::vector<Point>;

// A checked geometric seed for the existing optimizer, never a flight command.
class LateralGuide
{
public:
    struct Options {
        double resolution = 0.5;
        double radius = 28.0;
        double collision_step = 0.125;
        double clearance = 0.25;
        double center_weight = 0.0;
        CorridorCentering::Options centering;
        double max_height_delta = 3.0;
        double max_climb = 0.0; // Project launches enable a bounded combined XY/Z search.
        double vertical_resolution = 1.0;
        double vertical_weight = 1.8;
        double goal_advance_distance = 4.0;
        double rejoin_distance = 4.0;
        double continuity_weight = 2.0;
        double switch_confirmation_s = 1.0;
        double shortcut_budget_ms = 4.0;
        double shortcut_confirmation_s = 1.0;
        double shortcut_min_gain = 0.75;
        double shortcut_min_ratio = 0.05;
        double budget_ms = 30.0;
        int max_cells = 160000;
    };
    enum class State { DIRECT, DETOUR, BLOCKED, UNSUPPORTED };
    struct Result { State state; Path path; std::string reason; bool reused = false; };
    Options options;
    bool hasCommittedPath() const {return cached_.size()>1;}

    void reset() {
        cached_.clear(); have_mission_=false; failed_=false; side_=0;
        pending_switch_=false; direct_pending_=false; switch_observations_=0;search_.reset();
        shortcut_reference_.clear();shortcut_observations_=0;
        shortcut_rollback_.clear();
    }

    // A checked geometric shortcut is only a proposal. If the downstream
    // optimizer cannot produce an executable curve, retry the previous passage
    // instead of committing the failed geometry on every subsequent cycle.
    bool rejectShortcut() {
        if(shortcut_rollback_.empty())return false;
        cached_=std::move(shortcut_rollback_);side_=shortcut_rollback_side_;
        shortcut_reference_.clear();shortcut_observations_=0;
        search_.reset();direct_pending_=false;pending_switch_=false;
        return true;
    }
    void acceptShortcut() {shortcut_rollback_.clear();}

    static double distanceToPath(const Point &p,const Path &path) {
        double best=std::numeric_limits<double>::infinity();
        for(size_t i=1;i<path.size();++i) {
            const Point d=path[i]-path[i-1];
            const double t=d.squaredNorm()>1e-9 ? std::clamp((p-path[i-1]).dot(d)/d.squaredNorm(),0.0,1.0) : 0;
            best=std::min(best,(p-path[i-1]-t*d).norm());
        }
        return best;
    }

    Result plan(const Point &start,const Point &goal,const Point &mission,
                const Point &minimum,const Point &maximum,
                const std::function<bool(const Point &)> &free)
    {
        shortcut_rollback_.clear(); // The preceding proposal was accepted unless explicitly rejected.
        if (!start.allFinite() || !goal.allFinite() || !mission.allFinite() ||
            !minimum.allFinite() || !maximum.allFinite() || !validOptions())
            return {State::BLOCKED,{},"INVALID_INPUT"};
        if (!have_mission_ || (mission-mission_).norm()>0.10) {
            reset(); mission_=mission; have_mission_=true; origin_=start;
            axis_=mission-start; axis_.z()=0;
            if(axis_.norm()<0.1) {axis_=goal-start;axis_.z()=0;}
            if(axis_.norm()<0.1) axis_=Point::UnitX();
            axis_.normalize();
        }
        // With extra climbing disabled, retain the original vertical-leg planner.
        // Combined search also supports task endpoints at different heights.
        if(std::fabs(start.z()-goal.z())>options.max_height_delta && options.max_climb<=0) {
            cached_.clear();return {State::UNSUPPORTED,{},"VERTICAL_LEG"};
        }
        const auto begun=Clock::now();
        const auto expired=[&]() {
            return std::chrono::duration<double,std::milli>(Clock::now()-begun).count()>options.budget_ms;
        };
        const auto inside=[&](const Point &p) {
            return (p.array()>=minimum.array()).all()&&(p.array()<=maximum.array()).all();
        };
        const bool spatial=options.max_climb>0;
        const auto pointFree=[&](const Point &p) {
            if(!inside(p)||!free(p))return false;
            // GridMap's physical inflation always applies. Only the additional
            // guide padding tapers at the current free start, so it can leave a
            // tight margin without inventing a path through occupied voxels.
            const double padding=options.clearance*std::min(1.0,(p-start).norm()/0.75);
            for(int dx=-1;dx<=1;++dx)for(int dy=-1;dy<=1;++dy) {
                const Point q=p+Point(dx*padding,dy*padding,0);
                if(!inside(q)||!free(q))return false;
            }
            return true;
        };
        Point target=goal;
        double low_z=std::min(start.z(),target.z());
        double high_z=std::max(start.z(),target.z());
        const auto checkedPoint=[&](const Point &p) {
            if(spatial)return pointFree(p);
            const int layers=std::max(1,static_cast<int>(std::ceil((high_z-low_z)/options.collision_step)));
            for(int k=0;k<=layers;++k)
                if(!pointFree(Point(p.x(),p.y(),low_z+(high_z-low_z)*k/layers)))return false;
            return true;
        };
        const auto segmentFree=[&](const Point &a,const Point &b,
                                  Clock::time_point deadline=Clock::time_point::max()) {
            const double sample_step=std::min(0.05,options.collision_step);
            const int steps=std::max(1,static_cast<int>(std::ceil((b-a).norm()/sample_step)));
            for(int i=0;i<=steps;++i) {
                if((i&7)==0 && (expired()||Clock::now()>=deadline))return false;
                if(!checkedPoint(a+(b-a)*(static_cast<double>(i)/steps)))return false;
            }
            return true;
        };
        const auto centerPath=[&](const Path &original,
                                 Clock::time_point limit=Clock::time_point::max()) {
            if(options.center_weight<=0||original.size()<2||expired()||Clock::now()>=limit)return original;
            Path path{original.front()};
            for(size_t i=1;i<original.size();++i) {
                const int steps=std::max(1,static_cast<int>(std::ceil((original[i]-original[i-1]).norm())));
                for(int k=1;k<=steps;++k)path.push_back(original[i-1]+(original[i]-original[i-1])*k/steps);
            }
            const auto deadline=std::min(limit,begun+std::chrono::microseconds(static_cast<int64_t>(options.budget_ms*1000)));
            const auto occupied=[&](const Point &p) {return !inside(p)?-1:(free(p)?0:1);};
            bool moved=false;
            for(int pass=0;pass<2;++pass) {
              const Path snapshot=path; // Stable normals; sequential updates would create a zigzag.
              for(size_t i=1;i+1<path.size()&&Clock::now()<deadline;++i) {
                const auto ref=CorridorCentering::reference(snapshot[i],snapshot[i+1]-snapshot[i-1],options.centering,occupied,deadline);
                if(!ref.valid)continue;
                const double taper=std::min({1.0,(path[i]-start).norm()/3.0,(path[i]-goal).norm()/3.0});
                const Point candidate=snapshot[i]+std::min(1.0,options.center_weight)*ref.strength*taper*(ref.point-snapshot[i]);
                if((candidate-path[i]).norm()<.02)continue;
                if(segmentFree(path[i-1],candidate,deadline)&&segmentFree(candidate,path[i+1],deadline)) {
                    path[i]=candidate;moved=true;
                }
              }
            }
            return moved?path:original;
        };
        // Keep the committed side, but extend its checked tail as the global
        // carrot advances. A passed endpoint must never pull the UAV backwards.
        if(cached_.size()>1) {
            const Point tangent=cached_.back()-cached_[cached_.size()-2];
            const bool passed=tangent.norm()>1e-6&&(start-cached_.back()).dot(tangent.normalized())>0.25;
            if(passed) {cached_.clear();search_.reset();pending_switch_=false;shortcut_reference_.clear();}
            else if(inside(cached_.back())&&pointFree(cached_.back())&&
                    (cached_.back()-start).norm()>options.goal_advance_distance) {
                const bool extension=(goal-cached_.back()).dot(axis_)>0.2&&segmentFree(cached_.back(),goal);
                if(!extension)target=cached_.back();
                low_z=std::min(start.z(),target.z());high_z=std::max(start.z(),target.z());
            }
        }
        const auto pending=[&]() {
            failed_=false;
            return Result{State::BLOCKED,{},"SEARCH_PENDING expanded="+std::to_string(search_?search_->expanded:0)};
        };
        const auto blocked=[&](const std::string &reason) {
            search_.reset();failed_=true;failed_start_=start;failed_goal_=target;
            retry_at_=Clock::now()+std::chrono::milliseconds(200);
            pending_switch_=false;switch_observations_=0;
            return Result{State::BLOCKED,{},reason};
        };
        const auto pathSide=[&](const Path &path) {
            double extreme=0;
            for(const auto &p:path) {
                const Point d=p-origin_;
                const double lateral=axis_.x()*d.y()-axis_.y()*d.x();
                if(std::fabs(lateral)>std::fabs(extreme))extreme=lateral;
            }
            return std::fabs(extreme)<1.0 ? 0 : (extreme>0 ? 1 : -1);
        };
        const auto finish=[&](Path path,bool reused,bool confirmed_shortcut=false) {
            if(!reused&&!confirmed_shortcut)path=centerPath(path);
            if(!spatial) {
                const double total=length(path);double arc=0;
                for(size_t i=0;i<path.size();++i) {
                    if(i)arc+=(path[i]-path[i-1]).head<2>().norm();
                    path[i].z()=start.z()+(target.z()-start.z())*(total>1e-6 ? arc/total : 0);
                }
            }
            path.front()=start;path.back()=target;
            const int candidate_side=pathSide(path);
            if(!reused && !confirmed_shortcut && cached_.size()>1 && candidate_side!=side_) {
                if(!pending_switch_ || pending_side_!=candidate_side) {
                    pending_switch_=true;pending_side_=candidate_side;switch_since_=Clock::now();
                    switch_observations_=0;
                }
                ++switch_observations_;
                if(switch_observations_<3 ||
                   std::chrono::duration<double>(Clock::now()-switch_since_).count()<options.switch_confirmation_s)
                    return Result{State::BLOCKED,{},"SIDE_SWITCH_PENDING"};
            }
            if(confirmed_shortcut) {shortcut_rollback_=cached_;shortcut_rollback_side_=side_;}
            search_.reset();cached_=path;failed_=false;pending_switch_=false;direct_pending_=false;
            if(!reused) {shortcut_reference_.clear();shortcut_observations_=0;}
            side_=candidate_side;
            if(confirmed_shortcut&&path.size()==2) {
                cached_.clear();return Result{State::DIRECT,{},"CONFIRMED_LINE_OF_SIGHT"};
            }
            return Result{State::DETOUR,std::move(path),confirmed_shortcut?"CONFIRMED_SHORTCUT":spatial ? "SPATIAL" : "LATERAL",reused};
        };

        const auto routeScore=[&](const Path &path) {
            double score=0;
            for(size_t i=1;i<path.size();++i) {
                Point d=path[i]-path[i-1];d.z()*=options.vertical_weight;score+=d.norm();
                if(i+1<path.size()) {
                    const Point next=path[i+1]-path[i];
                    if(d.norm()>.01&&next.norm()>.01) {
                        const Point incoming=path[i]-path[i-1];
                        score+=1.0-std::clamp(incoming.normalized().dot(next.normalized()),-1.0,1.0);
                    }
                }
            }
            return score;
        };
        const auto shortcutSide=[](const Path &path) {
            Point axis=path.back()-path.front();axis.z()=0;
            if(axis.norm()<.1)return 0;
            axis.normalize();double extreme=0;
            for(const auto &p:path) {
                const Point d=p-path.front();const double lateral=axis.x()*d.y()-axis.y()*d.x();
                if(std::fabs(lateral)>std::fabs(extreme))extreme=lateral;
            }
            return std::fabs(extreme)<1.0?0:(extreme>0?1:-1);
        };

        // This runs only AFTER the old route is checked. Optional improvement
        // may use a few milliseconds; a failed/unfinished attempt keeps that safe
        // route instead of stopping flight or discarding the search frontier.
        const auto improveRoute=[&](const Path &previous) {
            const auto deadline=std::min(begun+std::chrono::microseconds(static_cast<int64_t>(options.budget_ms*1000)),
                Clock::now()+std::chrono::microseconds(static_cast<int64_t>(options.shortcut_budget_ms*1000)));
            const auto keep=[&]() {shortcut_reference_.clear();shortcut_observations_=0;return finish(previous,true);};
            Path candidate{previous.front()};
            for(size_t i=0;i+1<previous.size();) {
                size_t next=i+1;
                for(size_t j=previous.size()-1;j>i+1;--j) {
                    if(Clock::now()>=deadline)return keep();
                    if(segmentFree(previous[i],previous[j],deadline)) {next=j;break;}
                }
                candidate.push_back(previous[next]);i=next;
            }
            candidate=centerPath(candidate,deadline);
            if(Clock::now()>=deadline)return keep();
            const double old_score=routeScore(previous),gain=old_score-routeScore(candidate);
            if(length(candidate)>length(previous)+.05||
               gain<std::max(options.shortcut_min_gain,options.shortcut_min_ratio*old_score))return keep();
            // Require consistent geometry, not just a sequence of unrelated
            // shorter paths. Compare the overlap ahead of a moving start so a
            // 10 m/s aircraft can still confirm an improving route.
            const Point ahead=prefix(candidate,std::max(3.0,length(candidate)*.75)).back();
            const Point direction=candidate[1]-candidate[0];
            const bool consistent=shortcut_reference_.size()>1&&shortcutSide(candidate)==shortcutSide(shortcut_reference_)&&
                distanceToPath(ahead,shortcut_reference_)<1.0&&
                direction.normalized().dot((shortcut_reference_[1]-shortcut_reference_[0]).normalized())>.866;
            if(!consistent) {shortcut_since_=Clock::now();shortcut_observations_=0;}
            shortcut_reference_=candidate;++shortcut_observations_;
            if(shortcut_observations_<3||
               std::chrono::duration<double>(Clock::now()-shortcut_since_).count()<options.shortcut_confirmation_s)
                return finish(previous,true);
            return finish(std::move(candidate),false,true);
        };

        Path previous;
        if(cached_.size()>1) {
            size_t segment=1;Point projection=cached_.front();
            double nearest=std::numeric_limits<double>::infinity();
            for(size_t i=1;i<cached_.size();++i) {
                const Point d=cached_[i]-cached_[i-1];
                const double t=d.squaredNorm()>1e-9 ? std::clamp((start-cached_[i-1]).dot(d)/d.squaredNorm(),0.0,1.0) : 0;
                const Point p=cached_[i-1]+t*d;
                if((p-start).squaredNorm()<nearest) {nearest=(p-start).squaredNorm();projection=p;segment=i;}
            }
            previous={start};
            if((projection-start).norm()>0.05)previous.push_back(projection);
            for(size_t i=segment;i<cached_.size();++i)
                if((previous.back()-cached_[i]).norm()>0.05)previous.push_back(cached_[i]);
            if((previous.back()-target).norm()>0.05)previous.push_back(target);
            else previous.back()=target;
            bool valid=nearest<options.rejoin_distance*options.rejoin_distance && previous.size()>1;
            for(size_t i=1;valid&&i<previous.size();++i)valid=segmentFree(previous[i-1],previous[i]);
            if(valid)return improveRoute(previous);
            shortcut_reference_.clear();shortcut_observations_=0;
            if(expired())return blocked("CACHE_VALIDATION_BUDGET");
            // Keep the old geometry for a repair cost, even when one segment is
            // blocked. Clearing it here lets small map updates reverse the side.
        }
        if(segmentFree(start,target)) {
            if(cached_.empty()) {
                // A collision-free straight line can still hug one side of a
                // passage. Supply a centered seed before committing its corridor.
                auto centered=finish({start,target},false);
                if(centered.path.size()>2) {centered.reason="CENTERED_CORRIDOR";return centered;}
                cached_.clear();search_.reset();return {State::DIRECT,{},"LINE_OF_SIGHT"};
            }
            if(!direct_pending_) {direct_pending_=true;direct_since_=Clock::now();}
            if(std::chrono::duration<double>(Clock::now()-direct_since_).count()>=options.switch_confirmation_s) {
                search_.reset();cached_.clear();pending_switch_=false;failed_=false;
                return {State::DIRECT,{},"CONFIRMED_LINE_OF_SIGHT"};
            }
        } else direct_pending_=false;
        if(expired())return search_?pending():blocked("TIME_BUDGET");
        if(cached_.empty() && failed_ && (start-failed_start_).norm()<0.5 && (target-failed_goal_).norm()<0.5 && Clock::now()<retry_at_)
            return {State::BLOCKED,{},"RETRY_WAIT"};
        if(!inside(start)||!free(start))return blocked("START_OCCUPIED_OR_OUTSIDE_MAP");
        if(!checkedPoint(start))return blocked("START_HEIGHT_COLUMN_BLOCKED");
        if(!checkedPoint(target))return blocked("TARGET_CLEARANCE_BLOCKED");

        const bool resume=search_&&(start-search_->start).norm()<0.5&&(target-search_->goal).norm()<0.5&&
            (minimum-search_->minimum).norm()<1e-6&&(maximum-search_->maximum).norm()<1e-6&&
            options.resolution==search_->r&&options.max_climb==search_->max_climb;
        double r=options.resolution;
        double zr=options.vertical_resolution;
        double xmin=std::ceil(std::max(minimum.x(),start.x()-options.radius)/r)*r;
        double ymin=std::ceil(std::max(minimum.y(),start.y()-options.radius)/r)*r;
        double zmin=spatial ? low_z : start.z();
        // The climb allowance is relative to the original task, not renewed at
        // each replan while the aircraft climbs.
        const double zmax=spatial ? std::min({maximum.z(),high_z+options.max_climb,
            std::max(origin_.z(),mission_.z())+options.max_climb}) : zmin;
        int nx=static_cast<int>(std::floor((std::min(maximum.x(),start.x()+options.radius)-xmin)/r))+1;
        int ny=static_cast<int>(std::floor((std::min(maximum.y(),start.y()+options.radius)-ymin)/r))+1;
        if(nx<2||ny<2||static_cast<int64_t>(nx)*ny>options.max_cells)return blocked("SEARCH_BOUNDS");
        const int available_layers=options.max_cells/(nx*ny);
        if(spatial&&available_layers<2)return blocked("SEARCH_BOUNDS");
        if(spatial&&zmax>zmin)
            zr=std::max(zr,(zmax-zmin)/(available_layers-1));
        int nz=spatial ? static_cast<int>(std::floor((zmax-zmin)/zr))+1 : 1;
        if(nx<2||ny<2||nz<1||static_cast<int64_t>(nx)*ny*nz>options.max_cells)return blocked("SEARCH_BOUNDS");
        if(resume) {
            r=search_->r;zr=search_->zr;xmin=search_->xmin;ymin=search_->ymin;zmin=search_->zmin;
            nx=search_->nx;ny=search_->ny;nz=search_->nz;
        }
        const int plane=nx*ny,count=plane*nz;
        if(!resume) {
            search_=std::make_unique<SearchMemory>();auto &fresh=*search_;
            fresh.start=start;fresh.goal=target;fresh.minimum=minimum;fresh.maximum=maximum;
            fresh.r=r;fresh.zr=zr;fresh.xmin=xmin;fresh.ymin=ymin;fresh.zmin=zmin;
            fresh.nx=nx;fresh.ny=ny;fresh.nz=nz;fresh.max_climb=options.max_climb;fresh.previous=previous;
            fresh.cost.assign(count,std::numeric_limits<double>::infinity());
            fresh.parent.assign(count,-1);fresh.continuity.assign(count,-1);
        }
        auto &work=*search_;
        // Occupancy is refreshed each slice. A completed path is always checked
        // against the current map before it can seed a flight trajectory.

        const auto position=[&](int id) {return Point(xmin+(id%nx)*r,ymin+((id/nx)%ny)*r,zmin+(id/plane)*zr);};
        std::vector<int8_t> occupancy(count,-1);
        const auto cellFree=[&](int id) {
            if(occupancy[id]<0)occupancy[id]=checkedPoint(position(id))?0:1;
            return occupancy[id]==0;
        };
        const auto endpoint=[&](const Point &p) {
            const int x=std::lround((p.x()-xmin)/r),y=std::lround((p.y()-ymin)/r);
            const int z=spatial ? std::lround((p.z()-zmin)/zr) : 0;
            int best=-1;double distance=std::numeric_limits<double>::infinity();
            for(int dz=spatial?-1:0;dz<=(spatial?1:0);++dz)
                for(int dx=-2;dx<=2;++dx)for(int dy=-2;dy<=2;++dy) {
                    const int xx=x+dx,yy=y+dy,zz=z+dz;
                    if(xx<0||xx>=nx||yy<0||yy>=ny||zz<0||zz>=nz)continue;
                    const int id=zz*plane+yy*nx+xx;
                    const double d=(position(id)-p).squaredNorm();
                    if(d<distance&&cellFree(id)&&segmentFree(p,position(id))) {best=id;distance=d;}
                }
            return best;
        };
        // Endpoint checks can also consume a short slice. Keep a successful
        // connection and finish the other endpoint on the next call.
        if(work.first<0)work.first=endpoint(start);
        if(expired())return pending();
        if(work.last<0)work.last=endpoint(target);
        if(expired())return pending();
        const int first=work.first,last=work.last;
        if(first<0||last<0)return blocked("NO_ENDPOINT_CONNECTION");
        auto &open=work.open;auto &cost=work.cost;auto &parent=work.parent;auto &continuity=work.continuity;
        const auto metric=[&](Point d) {d.z()*=options.vertical_weight;return d.norm();};
        const auto heuristic=[&](int id) {
            const int dx=std::abs(id%nx-last%nx),dy=std::abs((id/nx)%ny-(last/nx)%ny);
            const int dz=std::abs(id/plane-last/plane);
            const double vz=zr*options.vertical_weight;
            return r*(std::max(dx,dy)+(std::sqrt(2.0)-1)*std::min(dx,dy))+dz*vz;
        };
        const auto continuityCost=[&](int id) {
            if(continuity[id]<0)continuity[id]=work.previous.size()>1 ?
                options.continuity_weight*std::min(3.0,distanceToPath(position(id),work.previous)) : 0;
            return continuity[id];
        };
        if(!work.initialized) {cost[first]=0;open.push({heuristic(first),0,first});work.initialized=true;}
        while(!work.reached&&!open.empty()) {
            if(expired())return pending();
            const SearchEntry current=open.top();open.pop();
            if(current.g>cost[current.id]+1e-9)continue;
            if(!cellFree(current.id))continue;
            if(current.id==last) {work.reached=true;break;}
            ++work.expanded;
            const int x=current.id%nx,y=(current.id/nx)%ny,z=current.id/plane;
            for(int dz=spatial?-1:0;dz<=(spatial?1:0);++dz)
                for(int dx=-1;dx<=1;++dx)for(int dy=-1;dy<=1;++dy) {
                    if(!dx&&!dy&&!dz)continue;
                    // Eight XY moves and two Z moves give a sparse connected
                    // search graph. Checked string pulling then joins these into
                    // simultaneous XY/Z segments for the spline optimizer.
                    if(dz&&(dx||dy))continue;
                    const int xx=x+dx,yy=y+dy,zz=z+dz;
                    if(xx<0||xx>=nx||yy<0||yy>=ny||zz<0||zz>=nz)continue;
                    const int id=zz*plane+yy*nx+xx;
                    if(!cellFree(id))continue;
                    // Reject diagonal corner cutting, including XY/Z face corners.
                    if(dx&&!cellFree(z*plane+y*nx+xx))continue;
                    if(dy&&!cellFree(z*plane+yy*nx+x))continue;
                    if(dz&&!cellFree(zz*plane+y*nx+x))continue;
                    const double edge=metric(Point(dx*r,dy*r,dz*zr));
                    const double next=current.g+edge*(1+continuityCost(id));
                    if(next+1e-9>=cost[id])continue;
                    if(!segmentFree(position(current.id),position(id))) {
                        if(expired()) {open.push(current);return pending();}
                        continue;
                    }
                    cost[id]=next;parent[id]=current.id;
                    // A small heuristic inflation bounds work near wide faces;
                    // collision checking, rather than optimality, is mandatory.
                    open.push({next+1.15*heuristic(id),next,id});
                }
        }
        if(!work.reached)return blocked("NO_DETOUR_PATH");
        if(expired())return pending();
        Path raw{target};
        for(int id=last;id>=0;id=parent[id])raw.push_back(position(id));
        raw.push_back(start);std::reverse(raw.begin(),raw.end());
        Path corners{raw.front()};
        for(size_t i=1;i+1<raw.size();++i) {
            const Point a=raw[i]-corners.back(),b=raw[i+1]-raw[i];
            if(a.norm()<1e-9)continue;
            if(b.norm()>1e-9 && a.normalized().dot(b.normalized())>1-1e-9)continue;
            corners.push_back(raw[i]);
        }
        corners.push_back(target);
        raw=std::move(corners);
        Path simplified{start};
        for(size_t i=0;i+1<raw.size();) {
            size_t next=i+1;
            for(size_t j=raw.size()-1;j>i+1&&!expired();--j)
                if(segmentFree(raw[i],raw[j])) {next=j;break;}
            simplified.push_back(raw[next]);i=next;
        }
        for(size_t i=1;i<simplified.size();++i)
            if(!segmentFree(simplified[i-1],simplified[i]))return expired()?pending():blocked("MAP_CHANGED_RETRY");
        return finish(std::move(simplified),false);
    }

    static double length(const Path &path) {
        double result=0;for(size_t i=1;i<path.size();++i)result+=(path[i]-path[i-1]).norm();return result;
    }
    static Path prefix(const Path &path,double distance) {
        if(path.empty())return {};
        Path result{path.front()};
        for(size_t i=1;i<path.size();++i) {
            const double step=(path[i]-result.back()).norm();
            if(step<1e-9)continue;
            if(step>=distance) {result.push_back(result.back()+(path[i]-result.back())*(distance/step));break;}
            result.push_back(path[i]);distance-=step;
        }
        return result;
    }

private:
    using Clock=std::chrono::steady_clock;
    struct SearchEntry {double f,g;int id;};
    struct SearchLater {bool operator()(const SearchEntry &a,const SearchEntry &b)const {
        if(a.f!=b.f)return a.f>b.f;
        if(a.g!=b.g)return a.g<b.g;
        return a.id>b.id;
    }};
    struct SearchMemory {
        Point start,goal,minimum,maximum;
        double r=0,zr=0,xmin=0,ymin=0,zmin=0,max_climb=0;
        int nx=0,ny=0,nz=0,first=-1,last=-1;
        size_t expanded=0;bool reached=false,initialized=false;
        Path previous;
        std::priority_queue<SearchEntry,std::vector<SearchEntry>,SearchLater> open;
        std::vector<double> cost,continuity;
        std::vector<int> parent;
    };
    std::unique_ptr<SearchMemory> search_;

    bool validOptions()const {
        return std::isfinite(options.resolution)&&options.resolution>=0.1 &&
            std::isfinite(options.radius)&&options.radius>0&&options.radius<=1000 &&
            std::isfinite(options.collision_step)&&options.collision_step>0 &&
            std::isfinite(options.clearance)&&options.clearance>=0 &&
            std::isfinite(options.center_weight)&&options.center_weight>=0&&options.center_weight<=10 &&
            std::isfinite(options.centering.probe_range)&&options.centering.probe_range>=.5&&options.centering.probe_range<=8 &&
            std::isfinite(options.centering.preferred_clearance)&&options.centering.preferred_clearance>=0&&
                options.centering.preferred_clearance<=options.centering.probe_range &&
            std::isfinite(options.max_height_delta)&&options.max_height_delta>=0 &&
            std::isfinite(options.max_climb)&&options.max_climb>=0 &&
            std::isfinite(options.vertical_resolution)&&options.vertical_resolution>=0.25 &&
            std::isfinite(options.vertical_weight)&&options.vertical_weight>=1 &&
            std::isfinite(options.goal_advance_distance)&&options.goal_advance_distance>0 &&
            std::isfinite(options.rejoin_distance)&&options.rejoin_distance>0 &&
            std::isfinite(options.continuity_weight)&&options.continuity_weight>=0 &&
            std::isfinite(options.switch_confirmation_s)&&options.switch_confirmation_s>=0 &&
            std::isfinite(options.shortcut_budget_ms)&&options.shortcut_budget_ms>0 &&
            std::isfinite(options.shortcut_confirmation_s)&&options.shortcut_confirmation_s>=0&&options.shortcut_confirmation_s<=5 &&
            std::isfinite(options.shortcut_min_gain)&&options.shortcut_min_gain>=0 &&
            std::isfinite(options.shortcut_min_ratio)&&options.shortcut_min_ratio>=0&&options.shortcut_min_ratio<1 &&
            std::isfinite(options.budget_ms)&&options.budget_ms>0&&options.max_cells>0;
    }
    Path cached_;
    Path shortcut_rollback_;
    int shortcut_rollback_side_=0;
    Path shortcut_reference_;
    int shortcut_observations_=0;
    Clock::time_point shortcut_since_;
    Point mission_=Point::Zero(),origin_=Point::Zero(),axis_=Point::UnitX();
    Point failed_start_=Point::Zero(),failed_goal_=Point::Zero();
    bool have_mission_=false,failed_=false,pending_switch_=false,direct_pending_=false;
    int side_=0,pending_side_=0,switch_observations_=0;
    Clock::time_point retry_at_,switch_since_,direct_since_;
};
} // namespace ego_guidance
