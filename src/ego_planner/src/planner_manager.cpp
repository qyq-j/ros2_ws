#include <ego_planner/planner_manager.h>
#include <path_searching/lateral_guide.h>
#include <limits>
#include <memory>
#include <thread>
#include "visualization_msgs/msg/marker.hpp" // zx-todo

namespace ego_planner
{
    namespace {
        void exactStart(Eigen::MatrixXd &points,double dt,const Eigen::Vector3d &position,
                        const Eigen::Vector3d &velocity,const Eigen::Vector3d &acceleration) {
            // Cubic uniform B-spline boundary equations. Least-squares fitting
            // alone slightly moves the first command on every trajectory switch.
            points.col(0)=position-dt*velocity+dt*dt*acceleration/3.0;
            points.col(1)=position-dt*dt*acceleration/6.0;
            points.col(2)=position+dt*velocity+dt*dt*acceleration/3.0;
        }
        void exactEnd(Eigen::MatrixXd &points,double dt,const Eigen::Vector3d &position,
                      const Eigen::Vector3d &velocity) {
            const int n=points.cols();
            points.col(n-3)=position-dt*velocity;
            points.col(n-2)=position;
            points.col(n-1)=position+dt*velocity;
        }
    }
    EGOPlannerManager::EGOPlannerManager() = default;

    EGOPlannerManager::~EGOPlannerManager() = default;

    void EGOPlannerManager::rememberPeer(size_t id)
    {
        if(id>=swarm_trajs_buf_.size())return;
        const auto &old=swarm_trajs_buf_[id];
        if(old.drone_id!=static_cast<int>(id)||old.duration_<=0)return;
        if(previous_peer_trajs_.size()<=id) {
            const size_t begin=previous_peer_trajs_.size();previous_peer_trajs_.resize(id+1);
            for(size_t i=begin;i<=id;++i) {previous_peer_trajs_[i].drone_id=-1;previous_peer_trajs_[i].duration_=0;}
        }
        if(old.start_time_<=clock_->now()||previous_peer_trajs_[id].drone_id<0)previous_peer_trajs_[id]=old;
    }

    const OneTrajDataOfSwarm *EGOPlannerManager::peerAt(size_t id,const rclcpp::Time &time) const
    {
        if(id>=swarm_trajs_buf_.size())return nullptr;
        const auto *peer=&swarm_trajs_buf_[id];
        if(peer->drone_id!=static_cast<int>(id)||!std::isfinite(peer->duration_)||peer->duration_<=0)return nullptr;
        if(time<peer->start_time_) {
            if(id>=previous_peer_trajs_.size())return nullptr;
            peer=&previous_peer_trajs_[id];
        }
        if(peer->drone_id!=static_cast<int>(id)||peer->duration_<=0||time<peer->start_time_)return nullptr;
        return peer;
    }

    void EGOPlannerManager::initPlanModules(rclcpp::Node::SharedPtr& node, PlanningVisualization::Ptr vis)
    {
        clock_ = node->get_clock();
        node->declare_parameter("manager/max_vel", -1.0);
        node->declare_parameter("manager/max_acc", -1.0);
        node->declare_parameter("manager/max_jerk", -1.0);
        node->declare_parameter("manager/feasibility_tolerance", 0.0);
        node->declare_parameter("manager/control_points_distance", -1.0);
        node->declare_parameter("manager/planning_horizon", 5.0);
        node->declare_parameter("manager/use_distinctive_trajs", false);
        guide_max_deviation_ = std::max(0.25, node->declare_parameter("manager/guide_max_deviation", 2.0));
        optimization_budget_ms_=std::clamp(node->declare_parameter("manager/optimization_budget_ms",100.0),1.0,300.0);
        node->declare_parameter("manager/drone_id", -1);

        node->get_parameter("manager/max_vel", pp_.max_vel_);
        node->get_parameter("manager/max_acc", pp_.max_acc_);
        node->get_parameter("manager/max_jerk", pp_.max_jerk_);
        node->get_parameter("manager/feasibility_tolerance", pp_.feasibility_tolerance_);
        node->get_parameter("manager/control_points_distance", pp_.ctrl_pt_dist);
        node->get_parameter("manager/planning_horizon", pp_.planning_horizen_);
        node->get_parameter("manager/use_distinctive_trajs", pp_.use_distinctive_trajs);
        node->get_parameter("manager/drone_id", pp_.drone_id);

        local_data_.traj_id_ = 0;
        local_data_.duration_=0;local_data_.start_time_=clock_->now();local_data_.start_pos_.setZero();
        grid_map_ = std::make_shared<GridMap>();
        // grid_map_->initMap(nh);
        grid_map_->initMap(node);

        bspline_optimizer_ = std::make_unique<BsplineOptimizer>();
        // bspline_optimizer_->setParam(nh);
        bspline_optimizer_->setParam(node);
        // A rolling-window target is a hard boundary condition. A free soft
        // endpoint can leave the checked window and be rejected indefinitely.
        bspline_optimizer_->setFixedEndpoint(true);
        bspline_optimizer_->setEnvironment(grid_map_, obj_predictor_);
        bspline_optimizer_->a_star_ = std::make_shared<AStar>();
        bspline_optimizer_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));

        visualization_ = vis;
    }

    bool EGOPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                          Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                          Eigen::Vector3d local_target_vel, bool flag_polyInit,
                                          bool flag_randomPolyTraj, std::optional<rclcpp::Time> start_time)
    {
        last_plan_failure_="OPTIMIZATION_FAILED";
        const auto wall_begin=std::chrono::steady_clock::now();
        validation_deadline_=wall_begin+std::chrono::microseconds(static_cast<int64_t>(optimization_budget_ms_*1000));
        // All nested A* calls and solver restarts share one wall-time budget.
        // Keep part of it for final hard validation rather than blocking map callbacks.
        bspline_optimizer_->setDeadline(wall_begin+std::chrono::microseconds(static_cast<int64_t>(optimization_budget_ms_*700)));
        if(start_time&&(*start_time-clock_->now()).seconds()<.02) {
            last_plan_failure_="HANDOVER_DEADLINE_MISSED";return false;
        }
        static int count = 0;
        printf("\033[47;30m\n[drone %d replan %d]==============================================\033[0m\n", pp_.drone_id,
               count++);

        if ((start_pt - local_target_pt).norm() < 0.2)
        {
            cout << "Close to goal" << endl;
            continous_failures_count_++;
            return false;
        }

        bspline_optimizer_->setLocalTargetPt(local_target_pt);

        // Compute durations remain monotonic even when simulated ROS time is paused.
        rclcpp::Clock elapsed_clock(RCL_STEADY_TIME);
        rclcpp::Time t_start = elapsed_clock.now();
        rclcpp::Duration t_init(0, 0), t_opt(0, 0), t_refine(0, 0);

        /*** STEP 1: INIT
        根据起始点和目标点的距离计算首个时间步长ts,向量的模大于0.1则用1.5倍否则用5倍
        ***/
        double ts = (start_pt - local_target_pt).norm() > 0.1
                        ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.5
                        : pp_.ctrl_pt_dist / pp_.max_vel_ * 5;
        // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
        vector<Eigen::Vector3d> point_set, start_end_derivatives;
        static bool flag_first_call = true, flag_force_polynomial = false;
        bool flag_regenerate = false;
        double continuation_time=0;
        bool continue_previous=false;
        if(guide_continue_previous_&&!flag_polyInit&&local_data_.traj_id_>0) {
            const double expected=std::clamp(((start_time?*start_time:clock_->now())-local_data_.start_time_).seconds(),0.0,local_data_.duration_);
            double best=std::numeric_limits<double>::infinity();
            for(double t=std::max(0.0,expected-0.3);t<std::min(local_data_.duration_,expected+1.0);t+=0.02) {
                const double error=(local_data_.position_traj_.evaluateDeBoorT(t)-start_pt).squaredNorm();
                if(error<best) {best=error;continuation_time=t;}
            }
            continue_previous=best<0.09 && local_data_.duration_-continuation_time>std::max(0.5,4*ts);
        }
        do
        {
            point_set.clear();
            start_end_derivatives.clear();
            flag_regenerate = false;

            // 这里如果正常进入if（通常为初次生成），则do部分只进行一次，即只清空一次点集；若进入else则有可能对异常情况重置flag_regenerate并再do一次
            if (guide_seed_.size() > 1 && (!continue_previous||flag_force_polynomial))
            {
                flag_first_call = false;
                flag_force_polynomial = false;
                double length = 0;
                for (size_t i=1;i<guide_seed_.size();++i) length += (guide_seed_[i]-guide_seed_[i-1]).norm();
                const int segments = std::max(6,static_cast<int>(std::ceil(length/std::max(0.2,pp_.ctrl_pt_dist))));
                const double spacing = length/segments;
                ts = std::max(0.05, spacing/std::max(0.1,pp_.max_vel_)*1.5);
                point_set.push_back(start_pt);
                double passed = 0;
                size_t segment = 1;
                for (int i=1;i<segments;++i) {
                    const double distance=i*spacing;
                    while (segment+1<guide_seed_.size() &&
                           passed+(guide_seed_[segment]-guide_seed_[segment-1]).norm()<distance) {
                        passed+=(guide_seed_[segment]-guide_seed_[segment-1]).norm(); ++segment;
                    }
                    const double part=(guide_seed_[segment]-guide_seed_[segment-1]).norm();
                    point_set.push_back(guide_seed_[segment-1]+(guide_seed_[segment]-guide_seed_[segment-1])*
                        (part>1e-9 ? std::clamp((distance-passed)/part,0.0,1.0) : 0));
                }
                point_set.push_back(local_target_pt);
                start_end_derivatives={start_vel,local_target_vel,start_acc,Eigen::Vector3d::Zero()};
            }
            else if (flag_first_call || flag_polyInit || flag_force_polynomial
                /*|| ( start_pt - local_target_pt ).norm() < 1.0*/)
            // Initial path generated from a min-snap traj by order.
            {
                flag_first_call = false;
                flag_force_polynomial = false;
                // 用于存储生成的轨迹
                PolynomialTraj gl_traj;

                double dist = (start_pt - local_target_pt).norm();
                // 判断 速度的平方/加速度 是否大于dist，并决定如何计算时间
                double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist
                                  ? sqrt(dist / pp_.max_acc_)
                                  : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ + 2 * pp_.max_vel_ / pp_
                                  .max_acc_;

                if (!flag_randomPolyTraj)
                // false生成一段单一的多项式轨迹，true生成一个包含随机插入点的轨迹
                {
                    gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt,
                                                                   local_target_vel, Eigen::Vector3d::Zero(), time);
                }
                else
                {
                    Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).
                        normalized();
                    Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizen_dir)).normalized();
                    Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                        (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizen_dir * 0.8 *
                        (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
                        (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 *
                        (-0.978 / (continous_failures_count_ + 0.989) + 0.989);
                    Eigen::MatrixXd pos(3, 3);
                    pos.col(0) = start_pt;
                    pos.col(1) = random_inserted_pt;
                    pos.col(2) = local_target_pt;
                    Eigen::VectorXd t(2);
                    t(0) = t(1) = time / 2;
                    gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc,
                                                          Eigen::Vector3d::Zero(), t);
                }

                double t;
                bool flag_too_far;
                ts *= 1.5; // ts will be divided by 1.5 in the next
                do
                {
                    ts /= 1.5;
                    point_set.clear();
                    flag_too_far = false;
                    Eigen::Vector3d last_pt = gl_traj.evaluate(0);
                    for (t = 0; t < time; t += ts)
                    {
                        Eigen::Vector3d pt = gl_traj.evaluate(t);
                        if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
                        {
                            flag_too_far = true;
                            break;
                        }
                        last_pt = pt;
                        point_set.push_back(pt);
                    }
                }
                while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
                t -= ts;
                start_end_derivatives.push_back(gl_traj.evaluateVel(0));
                start_end_derivatives.push_back(local_target_vel);
                start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
                start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
            }
            else // Initial path generated from previous trajectory.
            {
                double t;
                const double t_cur=continue_previous ? continuation_time :
                    std::clamp(((start_time?*start_time:clock_->now())-local_data_.start_time_).seconds(),0.0,std::max(0.0,local_data_.duration_-ts));

                vector<double> pseudo_arc_length;
                vector<Eigen::Vector3d> segment_point;
                pseudo_arc_length.push_back(0.0);
                for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
                {
                    segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
                    if (t > t_cur)
                    {
                        pseudo_arc_length.push_back(
                            (segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.
                            back());
                    }
                }
                t -= ts;

                double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.
                    max_vel_ * 2;
                if (poly_time > ts)
                {
                    PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(
                        local_data_.position_traj_.evaluateDeBoorT(t),
                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

                    for (t = ts; t < poly_time; t += ts)
                    {
                        if (!pseudo_arc_length.empty())
                        {
                            segment_point.push_back(gl_traj.evaluate(t));
                            pseudo_arc_length.push_back(
                                (segment_point.back() - segment_point[segment_point.size() - 2]).norm() +
                                pseudo_arc_length.back());
                        }
                        else
                        {
                            RCLCPP_ERROR(rclcpp::get_logger("ego_planner"), "pseudo_arc_length is empty, return!");
                            continous_failures_count_++;
                            return false;
                        }
                    }
                }

                double sample_length = 0;
                double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
                size_t id = 0;
                do
                {
                    cps_dist /= 1.5;
                    point_set.clear();
                    sample_length = 0;
                    id = 0;
                    while ((id <= pseudo_arc_length.size() - 2) && sample_length <= pseudo_arc_length.back())
                    {
                        if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
                        {
                            point_set.push_back(
                                (sample_length - pseudo_arc_length[id]) / (pseudo_arc_length[id + 1] - pseudo_arc_length
                                    [id]) * segment_point[id + 1] +
                                (pseudo_arc_length[id + 1] - sample_length) / (pseudo_arc_length[id + 1] -
                                    pseudo_arc_length[id]) * segment_point[id]);
                            sample_length += cps_dist;
                        }
                        else
                            id++;
                    }
                    point_set.push_back(local_target_pt);
                }
                while (point_set.size() < 7); // If the start point is very close to end point, this will help

                start_end_derivatives.push_back(start_vel);
                start_end_derivatives.push_back(local_target_vel);
                start_end_derivatives.push_back(start_acc);
                start_end_derivatives.push_back(Eigen::Vector3d::Zero());

                if (point_set.size() > pp_.planning_horizen_ / pp_.ctrl_pt_dist * 3)
                // The initial path is unnormally too long!
                {
                    flag_force_polynomial = true;
                    flag_regenerate = true;
                }
            }
        }
        while (flag_regenerate);

        // 将轨迹变为B样条轨迹
        Eigen::MatrixXd ctrl_pts, ctrl_pts_temp;
        start_end_derivatives[1]=local_target_vel;start_end_derivatives[3].setZero();
        UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
        exactStart(ctrl_pts,ts,start_pt,start_vel,start_acc);
        exactEnd(ctrl_pts,ts,local_target_pt,local_target_vel);

        vector<std::pair<int, int>> segments;
        bspline_optimizer_->setGuidePath(guide_seed_);
        segments = bspline_optimizer_->initControlPoints(ctrl_pts, true);
        // 计算时间差并更新时间
        auto now = elapsed_clock.now();
        t_init = now - t_start;
        t_start = now;

        /*** STEP 2: OPTIMIZE ***/
        bool flag_step_1_success = false;
        vector<vector<Eigen::Vector3d>> vis_trajs;

        // A committed guide already chooses the passage. Comparing opposite
        // rebound branches here can undo that decision on every sensor update.
        if (pp_.use_distinctive_trajs && guide_seed_.size() < 2)
        {
            // cout << "enter" << endl;
            std::vector<ControlPoints> trajs = bspline_optimizer_->distinctiveTrajs(segments);
            cout << "\033[1;33m"
                << "multi-trajs=" << trajs.size() << "\033[1;0m" << endl;

            double final_cost, min_cost = 999999.0;
            for (int i = trajs.size() - 1; i >= 0; i--)
            {
                if (bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts_temp, final_cost, trajs[i], ts))
                {
                    cout << "traj " << trajs.size() - i << " success." << endl;

                    flag_step_1_success = true;
                    if (final_cost < min_cost)
                    {
                        min_cost = final_cost;
                        ctrl_pts = ctrl_pts_temp;
                    }

                    // visualization
                    point_set.clear();
                    for (int j = 0; j < ctrl_pts_temp.cols(); j++)
                    {
                        point_set.push_back(ctrl_pts_temp.col(j));
                    }
                    vis_trajs.push_back(point_set);
                }
                else
                {
                    cout << "traj " << trajs.size() - i << " failed." << endl;
                }
            }

            t_opt = elapsed_clock.now() - t_start;

            visualization_->displayMultiInitPathList(vis_trajs, 0.2);
        }
        else
        {
            flag_step_1_success = bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
            t_opt = elapsed_clock.now() - t_start;
            // static int vis_id = 0;
            visualization_->displayInitPathList(point_set, 0.2, 0);
        }

        cout << "plan_success=" << flag_step_1_success << endl;
        if (!flag_step_1_success)
        {
            // A line-search failure can still leave a usable numerical iterate.
            // It must pass every hard boundary, dynamics, map and peer check below.
            if(!ctrl_pts.allFinite())return false;
        }

        t_start = elapsed_clock.now();

        UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
        pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

        /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
        // Note: Only adjust time in single drone mode. But we still allow drone_0 to adjust its time profile.
        if (pp_.drone_id <= 0)
        {
            // Time refinement is a soft optimization. Recheck its result and
            // make bounded further allocations instead of publishing an infeasible
            // spline or retrying the identical short trajectory indefinitely.
            for(int pass=0;pass<4;++pass) {
                if(bspline_optimizer_->timedOut())break;
                pos.setPhysicalLimits(pp_.max_vel_,pp_.max_acc_,pp_.feasibility_tolerance_);
                double ratio;
                if(pos.checkFeasibility(ratio,false))break;
                Eigen::MatrixXd optimal_control_points;
                const bool refined=refineTrajAlgo(pos,start_end_derivatives,std::max(1.05,ratio*1.05),ts,optimal_control_points);
                if(refined)pos=UniformBspline(optimal_control_points,3,ts);
                // On a solver rounding failure pos still contains the retimed
                // boundary-constrained seed. Only final hard validation can admit it.
            }

        }
        else
        {
            static bool print_once = true;
            if (print_once)
            {
                print_once = false;
                RCLCPP_ERROR(rclcpp::get_logger("ego_planner"), "IN SWARM MODE, REFINE DISABLED!");
            }
        }

        // t_refine = ros::Time::now() - t_start;
        t_refine = elapsed_clock.now() - t_start;

        if((pos.evaluateDeBoorT(0)-start_pt).norm()>1e-4 ||
           (pos.getDerivative().evaluateDeBoorT(0)-start_vel).norm()>1e-3 ||
           (pos.getDerivative().getDerivative().evaluateDeBoorT(0)-start_acc).norm()>1e-2) {
            last_plan_failure_="START_STATE_MISMATCH";return false;
        }
        if(!validateTrajectory(pos,start_time?*start_time:clock_->now(),true)) {
            if(last_plan_failure_!="DYNAMIC_LIMITS")return false;
            // Retiming samples while pinning a high incoming velocity can leave
            // an acceleration spike at the first free control point. Refit the
            // boundary-value problem itself, rather than stretching that spike.
            const double distance=(local_target_pt-start_pt).norm();
            const double sum_speed=start_vel.norm()+local_target_vel.norm();
            const double base=std::max({.5,distance/std::max(.1,pp_.max_vel_),
                (local_target_vel-start_vel).norm()/std::max(.1,pp_.max_acc_),
                sum_speed>.2?2*distance/sum_speed:std::max(2*std::sqrt(distance/std::max(.1,pp_.max_acc_)),1.5*distance/std::max(.1,pp_.max_vel_))});
            bool admitted=false;
            for(int attempt=0;attempt<6;++attempt) {
                if(std::chrono::steady_clock::now()>=validation_deadline_)break;
                if(start_time&&(*start_time-clock_->now()).seconds()<.03)break;
                const double duration=base*std::pow(1.15,attempt);
                auto polynomial=PolynomialTraj::one_segment_traj_gen(start_pt,start_vel,start_acc,local_target_pt,local_target_vel,Eigen::Vector3d::Zero(),duration);
                const int segments=std::clamp(static_cast<int>(std::ceil(duration/.1)),8,120);
                const double step=duration/segments;
                vector<Eigen::Vector3d> samples;
                for(int i=0;i<=segments;++i)samples.push_back(polynomial.evaluate(i*step));
                vector<Eigen::Vector3d> derivatives{start_vel,local_target_vel,start_acc,Eigen::Vector3d::Zero()};
                Eigen::MatrixXd control;
                UniformBspline::parameterizeToBspline(step,samples,derivatives,control);
                exactStart(control,step,start_pt,start_vel,start_acc);exactEnd(control,step,local_target_pt,local_target_vel);
                UniformBspline candidate(control,3,step);
                auto feasible=candidate;double ratio;
                feasible.setPhysicalLimits(pp_.max_vel_,pp_.max_acc_,pp_.feasibility_tolerance_);
                if(!feasible.checkFeasibility(ratio,false))continue;
                if(validateTrajectory(candidate,start_time?*start_time:clock_->now(),true)) {
                    pos=candidate;admitted=true;break;
                }
            }
            if(!admitted)return false;
            RCLCPP_INFO_THROTTLE(rclcpp::get_logger("ego_planner"),*clock_,1000,
                "Use fully checked boundary polynomial after infeasible time refinement");
        }

        // save planned results
        if(start_time&&(*start_time-clock_->now()).seconds()<.02) {
            last_plan_failure_="HANDOVER_DEADLINE_MISSED";
            return false; // Preserve the complete previous trajectory and ID.
        }
        updateTrajInfo(pos,start_time?*start_time:clock_->now());
        last_plan_failure_.clear();

        static double sum_time = 0;
        static int count_success = 0;

        sum_time += (t_init + t_opt + t_refine).seconds();

        count_success++;

        // cout << "total time:\033[42m" << (t_init + t_opt + t_refine).toSec() << "\033[0m,optimize:" << (t_init + t_opt).toSec() << ",refine:" << t_refine.toSec() << ",avg_time=" << sum_time / count_success << endl;
        cout << "total time:\033[42m" << (t_init + t_opt + t_refine).seconds() << "\033[0m,optimize:" << (t_init +
            t_opt).seconds() << ",refine:" << t_refine.seconds() << ",avg_time=" << sum_time / count_success << endl;

        // success. YoY
        continous_failures_count_ = 0;
        return true;
    }

    bool EGOPlannerManager::validateTrajectory(const UniformBspline &pos,const rclcpp::Time &start_time,bool guide)
    {
        if(grid_map_->getOdomDepthTimeout()) {last_plan_failure_="MAP_INPUT_STALE";return false;}
        auto checked=pos;double ratio;
        checked.setPhysicalLimits(pp_.max_vel_,pp_.max_acc_,pp_.feasibility_tolerance_);
        if(!checked.checkFeasibility(ratio,false)) {
            RCLCPP_WARN(rclcpp::get_logger("ego_planner"),"Reject dynamic limits after refinement: required time ratio=%.4f",ratio);
            last_plan_failure_="DYNAMIC_LIMITS";return false;
        }
        const double check_dt=std::min(0.02,grid_map_->getResolution()/(2*std::max(0.1,pp_.max_vel_)));
        const double end=pos.getTimeSum();
        if (!std::isfinite(end) || end<=0) return false;
        for (double t=0;t<end+check_dt;t+=check_dt) {
            if(std::chrono::steady_clock::now()>=validation_deadline_) {
                last_plan_failure_="VALIDATION_TIME_BUDGET";return false;
            }
            const auto p=pos.evaluateDeBoorT(std::min(t,end));
            const int occupancy=p.allFinite()?grid_map_->getInflateOccupancy(p):-1;
            if (!p.allFinite() || occupancy!=0) {
                last_plan_failure_=occupancy<0?"OUTSIDE_LOCAL_MAP":"OCCUPIED";
                Eigen::Vector3d origin,size;grid_map_->getRegion(origin,size);
                RCLCPP_WARN(rclcpp::get_logger("ego_planner"),
                    "Reject final spline: %s t=%.2f p=(%.2f %.2f %.2f) map=[%.2f..%.2f %.2f..%.2f %.2f..%.2f]",
                    last_plan_failure_.c_str(),t,p.x(),p.y(),p.z(),origin.x(),origin.x()+size.x(),origin.y(),origin.y()+size.y(),origin.z(),origin.z()+size.z());
                ++continous_failures_count_;
                return false;
            }
            for(size_t id=0;id<swarm_trajs_buf_.size();++id) {
                const auto absolute=start_time+rclcpp::Duration::from_seconds(std::min(t,end));
                const auto *peer=peerAt(id,absolute);
                if(!peer||peer->drone_id==pp_.drone_id)continue;
                const double peer_t=std::clamp((absolute-peer->start_time_).seconds(),0.0,peer->duration_);
                if((p-peer->position_traj_.evaluateDeBoorT(peer_t)).norm()<getSwarmClearance()) {
                    last_plan_failure_="PEER_COLLISION";return false;
                }
            }
            if (guide && guide_seed_.size()>1 &&
                ego_guidance::LateralGuide::distanceToPath(p,guide_seed_)>guide_max_deviation_) {
                // The guide selects a passage, not a fixed-width flight tube.
                // Incoming momentum may need a wider turn in the SAME passage.
                // Beyond the nominal tube require a collision-free connection
                // back to the nearest guide segment. Merely increasing/removing
                // the distance limit would also admit a different side of a wall.
                Eigen::Vector3d projection=guide_seed_.front();
                double nearest=std::numeric_limits<double>::infinity();
                for(size_t i=1;i<guide_seed_.size();++i) {
                    const Eigen::Vector3d delta=guide_seed_[i]-guide_seed_[i-1];
                    const double fraction=delta.squaredNorm()>1e-9?
                        std::clamp((p-guide_seed_[i-1]).dot(delta)/delta.squaredNorm(),0.,1.):0.;
                    const Eigen::Vector3d q=guide_seed_[i-1]+fraction*delta;
                    if((p-q).squaredNorm()<nearest) {nearest=(p-q).squaredNorm();projection=q;}
                }
                const int steps=std::max(1,int(std::ceil((p-projection).norm()/(grid_map_->getResolution()*.5))));
                for(int i=0;i<=steps;++i) {
                    if(std::chrono::steady_clock::now()>=validation_deadline_) {
                        last_plan_failure_="VALIDATION_TIME_BUDGET";return false;
                    }
                    if(grid_map_->getInflateOccupancy(p+(projection-p)*(double(i)/steps))!=0) {
                        last_plan_failure_="OUTSIDE_GUIDE_CORRIDOR";
                        RCLCPP_WARN(rclcpp::get_logger("ego_planner"),
                            "Reject final spline: obstacle separates curve from committed passage at t=%.2f",t);
                        ++continous_failures_count_;return false;
                    }
                }
            }
        }

        if(grid_map_->getOdomDepthTimeout()) {last_plan_failure_="MAP_INPUT_STALE";return false;}
        return true;
    }

    bool EGOPlannerManager::guideRecovery(const Eigen::Vector3d &start,const Eigen::Vector3d &velocity,
                                         const Eigen::Vector3d &acceleration,const rclcpp::Time &start_time,
                                         const Eigen::Vector3d &end_velocity)
    {
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(40);
        guide_recovery_smooth_=false;
        if(guide_seed_.size()<2||guide_seed_.size()>128||!start.allFinite()||!velocity.allFinite()||
           !acceleration.allFinite()||!end_velocity.allFinite()||(guide_seed_.front()-start).norm()>.05||
           grid_map_->getOdomDepthTimeout())return false;
        for(const auto &point:guide_seed_)
            if(!point.allFinite()||grid_map_->getInflateOccupancy(point)!=0)return false;
        // A previously checked passage can become blocked between its sparse
        // vertices. Do not let a prefix retry silently choose another passage.
        const double sample_step=std::min(.05,grid_map_->getResolution()*.5);
        for(size_t i=1;i<guide_seed_.size();++i) {
            const int samples=std::max(1,int(std::ceil((guide_seed_[i]-guide_seed_[i-1]).norm()/sample_step)));
            for(int k=1;k<samples;++k) {
                if(std::chrono::steady_clock::now()>=deadline||
                   grid_map_->getInflateOccupancy(guide_seed_[i-1]+(guide_seed_[i]-guide_seed_[i-1])*(double(k)/samples))!=0)return false;
            }
        }
        validation_deadline_=std::min(deadline,std::chrono::steady_clock::now()+std::chrono::milliseconds(12));
        if(guideRecoveryImpl(start,velocity,acceleration,start_time,end_velocity))return true;
        validation_deadline_=deadline;
        // A distant second/third bend may be infeasible in one local spline.
        // Try a checked forward prefix without changing the mission endpoint or
        // the committed passage. All attempts share the SAME wall-time deadline.
        const auto original=guide_seed_;
        const double full_length=ego_guidance::LateralGuide::length(original);
        for(double fraction:{.75,.5}) {
            if(full_length<6||(start_time-clock_->now()).seconds()<.02||
               std::chrono::steady_clock::now()>=validation_deadline_)break;
            guide_seed_=ego_guidance::LateralGuide::prefix(original,full_length*fraction);
            if(guide_seed_.size()<2)continue;
            const Eigen::Vector3d tangent=guide_seed_.back()-guide_seed_[guide_seed_.size()-2];
            if(tangent.norm()<.01)continue;
            const double speed=std::min(pp_.max_vel_*.6,std::sqrt(pp_.max_acc_*full_length*fraction));
            const Eigen::Vector3d terminal=tangent.normalized()*std::min(end_velocity.norm(),speed);
            // A fitted short spline can keep the incoming tangent where merely
            // pinning it onto an arc-length polygon cannot. Bound this retry by
            // the remaining recovery budget, not another independent 100 ms.
            const double remaining_ms=std::chrono::duration<double,std::milli>(deadline-std::chrono::steady_clock::now()).count();
            const double saved_budget=optimization_budget_ms_;
            optimization_budget_ms_=std::min({saved_budget,12.0,remaining_ms});
            const bool fitted=remaining_ms>=1.0&&reboundReplan(start,velocity,acceleration,
                guide_seed_.back(),terminal,true,false,start_time);
            optimization_budget_ms_=saved_budget;validation_deadline_=deadline;
            if(fitted||guideRecoveryImpl(start,velocity,acceleration,start_time,terminal)) {
                if(fitted)guide_recovery_smooth_=true;
                guide_seed_=original;
                RCLCPP_INFO_THROTTLE(rclcpp::get_logger("ego_planner"),*clock_,1000,
                    "Use checked forward guide prefix %.1fm of %.1fm; mission goal preserved",full_length*fraction,full_length);
                return true;
            }
        }
        guide_seed_=original;return false;
    }

    bool EGOPlannerManager::guideRecoveryImpl(const Eigen::Vector3d &start,const Eigen::Vector3d &velocity,
                                             const Eigen::Vector3d &acceleration,const rclcpp::Time &start_time,
                                             const Eigen::Vector3d &end_velocity)
    {
        guide_recovery_smooth_=false;
        if(guide_seed_.size()<2||!start.allFinite()||!velocity.allFinite()||!acceleration.allFinite()||
           (guide_seed_.front()-start).norm()>.05||grid_map_->getOdomDepthTimeout())return false;
        const std::string original_failure=last_plan_failure_;
        // Recover along the checked passage with exact incoming p/v/a.
        // Rounded candidates are preferred; the original rest-to-rest polygon
        // remains a last fallback. Neither bypasses hard safety validation.
        std::vector<Eigen::Vector3d> vertices{start};
        for(size_t i=1;i<guide_seed_.size();++i) {
            if(!guide_seed_[i].allFinite())return false;
            if((guide_seed_[i]-vertices.back()).norm()>.01)vertices.push_back(guide_seed_[i]);
        }
        if(vertices.size()<2||vertices.size()>128)return false;
        // Prefer a rounded cubic control polygon. Uniform arc-length spacing
        // gives a nonzero tangent through bends, unlike tripling every vertex.
        // Try broad rounding first, then reduce it for a narrow passage. Every
        // candidate still passes the full map/peer/corridor/dynamics checks.
        std::vector<double> arc(vertices.size(),0.);
        for(size_t i=1;i<vertices.size();++i)arc[i]=arc[i-1]+(vertices[i]-vertices[i-1]).norm();
        for(double spacing:{2.0,1.0,.5,.25}) {
            if(std::chrono::steady_clock::now()>=validation_deadline_)break;
            const int segments=std::clamp(int(std::ceil(arc.back()/spacing)),4,124);
            const double step=arc.back()/segments;
            std::vector<Eigen::Vector3d> samples; samples.reserve(segments+1);
            size_t segment=1;
            for(int i=0;i<=segments;++i) {
                const double distance=arc.back()*i/segments;
                while(segment+1<arc.size()&&arc[segment]<distance)++segment;
                const double fraction=std::clamp((distance-arc[segment-1])/(arc[segment]-arc[segment-1]),0.,1.);
                samples.push_back(vertices[segment-1]+fraction*(vertices[segment]-vertices[segment-1]));
            }
            double smooth_dt=1.05*std::max({.05,step/std::max(.1,pp_.max_vel_*.75),
                std::sqrt(1.5*step/std::max(.1,pp_.max_acc_))});
            for(int attempt=0;attempt<4;++attempt) {
                if(std::chrono::steady_clock::now()>=validation_deadline_||(start_time-clock_->now()).seconds()<.02)break;
                Eigen::MatrixXd controls(3,samples.size()+4);
                for(int i=0;i<3;++i)controls.col(i)=start;
                for(size_t i=1;i+1<samples.size();++i)controls.col(i+2)=samples[i];
                for(int i=controls.cols()-3;i<controls.cols();++i)controls.col(i)=vertices.back();
                exactStart(controls,smooth_dt,start,velocity,acceleration);
                exactEnd(controls,smooth_dt,vertices.back(),end_velocity);
                UniformBspline candidate(controls,3,smooth_dt);
                auto checked=candidate;double ratio;
                checked.setPhysicalLimits(pp_.max_vel_,pp_.max_acc_,pp_.feasibility_tolerance_);
                if(!checked.checkFeasibility(ratio,false)) {smooth_dt*=std::max(1.1,ratio*1.02);continue;}
                // Bound vector norms as well as the optimizer's axis limits.
                // A derivative B-spline lies in its derivative control hull.
                double norm_ratio=1.;
                const auto v_controls=candidate.getDerivative().getControlPoint();
                const auto a_controls=candidate.getDerivative().getDerivative().getControlPoint();
                for(int i=0;i<v_controls.cols();++i)norm_ratio=std::max(norm_ratio,v_controls.col(i).norm()/pp_.max_vel_);
                for(int i=0;i<a_controls.cols();++i)norm_ratio=std::max(norm_ratio,std::sqrt(a_controls.col(i).norm()/pp_.max_acc_));
                if(norm_ratio>1.000001) {smooth_dt*=norm_ratio*1.02;continue;}
                if(validateTrajectory(candidate,start_time,true)&&(start_time-clock_->now()).seconds()>=.02) {
                    updateTrajInfo(candidate,start_time);guide_recovery_smooth_=true;last_plan_failure_.clear();return true;
                }
                break; // Retiming cannot repair a geometric collision.
            }
        }
        // A passage too sharp/narrow for continuous flight retains the checked
        // stop-at-corner fallback rather than relaxing collision constraints.
        double longest=0;
        for(size_t i=1;i<vertices.size();++i)longest=std::max(longest,(vertices[i]-vertices[i-1]).norm());
        double dt=1.05*std::max({.1,longest/std::max(.1,pp_.max_vel_),
            std::sqrt(longest/std::max(.1,pp_.max_acc_))});
        for(int attempt=0;attempt<4;++attempt) {
            if((start_time-clock_->now()).seconds()<.02||std::chrono::steady_clock::now()>=validation_deadline_)break;
            Eigen::MatrixXd controls(3,3*vertices.size());
            for(size_t i=0;i<vertices.size();++i)
                for(int repeat=0;repeat<3;++repeat)controls.col(3*i+repeat)=vertices[i];
            exactStart(controls,dt,start,velocity,acceleration);
            UniformBspline candidate(controls,3,dt);
            auto checked=candidate;double ratio;
            checked.setPhysicalLimits(pp_.max_vel_,pp_.max_acc_,pp_.feasibility_tolerance_);
            if(!checked.checkFeasibility(ratio,false)) {dt*=std::max(1.1,ratio*1.02);continue;}
            if(validateTrajectory(candidate,start_time,true)&&(start_time-clock_->now()).seconds()>=.02) {
                updateTrajInfo(candidate,start_time);last_plan_failure_.clear();return true;
            }
            break; // Increasing time cannot repair occupied geometry.
        }
        last_plan_failure_=original_failure;
        return false;
    }

    bool EGOPlannerManager::brakeTrajectory(const LocalTrajData &previous,const rclcpp::Time &start_time)
    {
        validation_deadline_=std::chrono::steady_clock::now()+std::chrono::milliseconds(40);
        const double begin=std::clamp((start_time-previous.start_time_).seconds(),0.0,previous.duration_);
        const double remaining=previous.duration_-begin;
        const auto position=previous.position_traj_.evaluateDeBoorT(begin);
        const auto velocity=previous.velocity_traj_.evaluateDeBoorT(begin);
        const auto acceleration=previous.acceleration_traj_.evaluateDeBoorT(begin);
        if(remaining<.2||velocity.norm()<.2)return false;
        // Monotone time warp with short acceleration ramps: q'(0)=1,
        // q''(0)=0, q'(T)=q''(T)=0, q(T)=T/2. Follow checked geometry,
        // rather than inventing
        // a straight braking line into an obstacle beside a curved passage.
        const double duration=std::max(1.0,1.15*velocity.norm()/std::max(.1,pp_.max_acc_));
        if(duration*.5>remaining-.02)return false;
        const int segments=std::max(12,static_cast<int>(std::ceil(duration/.05)));
        const double dt=duration/segments;
        vector<Eigen::Vector3d> points;
        for(int i=0;i<=segments;++i) {
            const double u=static_cast<double>(i)/segments;
            constexpr double ramp=.05;
            const auto cube=[](double x){return std::pow(std::max(0.0,x),3);};
            const double q=duration*(u-(cube(u)-cube(u-ramp)-cube(u-1+ramp))/(6*ramp*(1-ramp)));
            points.push_back(previous.position_traj_.evaluateDeBoorT(begin+q));
        }
        vector<Eigen::Vector3d> derivatives{velocity,Eigen::Vector3d::Zero(),acceleration,Eigen::Vector3d::Zero()};
        Eigen::MatrixXd control;
        UniformBspline::parameterizeToBspline(dt,points,derivatives,control);
        exactStart(control,dt,position,velocity,acceleration);exactEnd(control,dt,points.back(),Eigen::Vector3d::Zero());
        UniformBspline braking(control,3,dt);
        if(!validateTrajectory(braking,start_time,false)||(start_time-clock_->now()).seconds()<.02)return false;
        updateTrajInfo(braking,start_time);last_plan_failure_.clear();return true;
    }

    bool EGOPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
    {
        Eigen::MatrixXd control_points(3, 6);
        for (int i = 0; i < 6; i++)
        {
            control_points.col(i) = stop_pos;
        }

        updateTrajInfo(UniformBspline(control_points, 3, 1.0), clock_->now());

        return true;
    }

    bool EGOPlannerManager::checkCollision(int drone_id)
    {
        // Simulated ROS time need not be a UNIX epoch timestamp.
        if (local_data_.traj_id_ <= 0)
            return false;

        // double my_traj_start_time = local_data_.start_time_.toSec();
        // double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.toSec();
        double my_traj_start_time = local_data_.start_time_.seconds();
        double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.seconds();

        double t_start = max(my_traj_start_time, other_traj_start_time);
        double t_end = min(my_traj_start_time + local_data_.duration_ * 2 / 3,
                           other_traj_start_time + swarm_trajs_buf_[drone_id].duration_);

        for (double t = t_start; t < t_end; t += 0.03)
        {
            if ((local_data_.position_traj_.evaluateDeBoorT(t - my_traj_start_time) - swarm_trajs_buf_[drone_id].
                    position_traj_.evaluateDeBoorT(t - other_traj_start_time)).norm() < bspline_optimizer_->
                getSwarmClearance())
            {
                return true;
            }
        }

        return false;
    }

    bool EGOPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& start_vel,
                                                    const Eigen::Vector3d& start_acc,
                                                    const std::vector<Eigen::Vector3d>& waypoints,
                                                    const Eigen::Vector3d& end_vel, const Eigen::Vector3d& end_acc)
    {
        // generate global reference trajectory

        vector<Eigen::Vector3d> points;
        points.push_back(start_pos);

        for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
        {
            points.push_back(waypoints[wp_i]);
        }

        double total_len = 0;
        total_len += (start_pos - waypoints[0]).norm();
        for (size_t i = 0; i < waypoints.size() - 1; i++)
        {
            total_len += (waypoints[i + 1] - waypoints[i]).norm();
        }

        // insert intermediate points if too far
        vector<Eigen::Vector3d> inter_points;
        double dist_thresh = max(total_len / 8, 4.0);

        for (size_t i = 0; i < points.size() - 1; ++i)
        {
            inter_points.push_back(points.at(i));
            double dist = (points.at(i + 1) - points.at(i)).norm();

            if (dist > dist_thresh)
            {
                int id_num = floor(dist / dist_thresh) + 1;

                for (int j = 1; j < id_num; ++j)
                {
                    Eigen::Vector3d inter_pt =
                        points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
                    inter_points.push_back(inter_pt);
                }
            }
        }

        inter_points.push_back(points.back());

        int pt_num = inter_points.size();
        Eigen::MatrixXd pos(3, pt_num);
        for (int i = 0; i < pt_num; ++i)
            pos.col(i) = inter_points[i];

        Eigen::VectorXd time(pt_num - 1);
        for (int i = 0; i < pt_num - 1; ++i)
        {
            time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
        }

        time(0) *= 2.0;
        time(time.rows() - 1) *= 2.0;

        PolynomialTraj gl_traj;
        if (pos.cols() >= 3)
            gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
        else if (pos.cols() == 2)
            gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, pos.col(1), end_vel,
                                                           end_acc, time(0));
        else
            return false;

        auto time_now = clock_->now();

        global_data_.setGlobalTraj(gl_traj, time_now);

        return true;
    }

    bool EGOPlannerManager::planGlobalTraj(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& start_vel,
                                           const Eigen::Vector3d& start_acc,
                                           const Eigen::Vector3d& end_pos, const Eigen::Vector3d& end_vel,
                                           const Eigen::Vector3d& end_acc)
    {
        // generate global reference trajectory

        vector<Eigen::Vector3d> points;
        points.push_back(start_pos);
        points.push_back(end_pos);

        // insert intermediate points if too far
        vector<Eigen::Vector3d> inter_points;
        const double dist_thresh = 4.0;

        for (size_t i = 0; i < points.size() - 1; ++i)
        /*挨个读取点并计算点距判断是否需要插点，随后计算插点并写入矩阵，最后根据插点数量生成全局轨迹
          最终返回值为是否规划成功的布尔值 */
        {
            inter_points.push_back(points.at(i));
            double dist = (points.at(i + 1) - points.at(i)).norm();

            if (dist > dist_thresh)
            {
                int id_num = floor(dist / dist_thresh) + 1;

                for (int j = 1; j < id_num; ++j)
                {
                    Eigen::Vector3d inter_pt =
                        points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
                    inter_points.push_back(inter_pt);
                }
            }
        }

        inter_points.push_back(points.back());

        // write position matrix
        int pt_num = inter_points.size();
        Eigen::MatrixXd pos(3, pt_num);
        for (int i = 0; i < pt_num; ++i)
            pos.col(i) = inter_points[i];

        Eigen::Vector3d zero(0, 0, 0);
        Eigen::VectorXd time(pt_num - 1);
        for (int i = 0; i < pt_num - 1; ++i)
        {
            time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
        }

        time(0) *= 2.0;
        time(time.rows() - 1) *= 2.0;

        PolynomialTraj gl_traj;
        if (pos.cols() >= 3)
            gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
        else if (pos.cols() == 2)
            gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, end_pos, end_vel, end_acc,
                                                           time(0));
        else
            return false;

        auto time_now = clock_->now();

        global_data_.setGlobalTraj(gl_traj, time_now);

        return true;
    }

    bool EGOPlannerManager::refineTrajAlgo(UniformBspline& traj, vector<Eigen::Vector3d>& start_end_derivative,
                                           double ratio, double& ts, Eigen::MatrixXd& optimal_control_points)
    {
        double t_inc;

        Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

        // std::cout << "ratio: " << ratio << std::endl;
        reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

        traj = UniformBspline(ctrl_pts, 3, ts);

        double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
        bspline_optimizer_->ref_pts_.clear();
        for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
            bspline_optimizer_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

        bool success = bspline_optimizer_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

        return success;
    }

    void EGOPlannerManager::updateTrajInfo(const UniformBspline& position_traj, const rclcpp::Time time_now)
    {
        local_data_.start_time_ = time_now;
        local_data_.position_traj_ = position_traj;
        local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
        local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
        local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
        local_data_.duration_ = local_data_.position_traj_.getTimeSum();
        local_data_.traj_id_ += 1;
    }

    void EGOPlannerManager::reparamBspline(UniformBspline& bspline, vector<Eigen::Vector3d>& start_end_derivative,
                                           double ratio,
                                           Eigen::MatrixXd& ctrl_pts, double& dt, double& time_inc)
    {
        double time_origin = bspline.getTimeSum();
        int seg_num = bspline.getControlPoint().cols() - 3;

        bspline.lengthenTime(ratio);
        double duration = bspline.getTimeSum();
        dt = duration / double(seg_num);
        time_inc = duration - time_origin;

        vector<Eigen::Vector3d> point_set;
        for (double time = 0.0; time <= duration + 1e-4; time += dt)
        {
            point_set.push_back(bspline.evaluateDeBoorT(time));
        }
        UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
        exactStart(ctrl_pts,dt,point_set.front(),start_end_derivative[0],start_end_derivative[2]);
        exactEnd(ctrl_pts,dt,point_set.back(),start_end_derivative[1]);
    }
} // namespace ego_planner
