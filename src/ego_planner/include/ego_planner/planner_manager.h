#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <stdlib.h>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>
#include <traj_utils/msg/data_disp.hpp>
#include <plan_env/grid_map.h>
#include <plan_env/obj_predictor.h>
#include <traj_utils/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>
#include <optional>
#include <traj_utils/planning_visualization.h>

#ifdef EGO_RUNTIME_REGRESSION
class EgoRuntimeRegression;
#endif

namespace ego_planner
{
    // Fast Planner Manager
    // Key algorithms of mapping and planning are called

    class EGOPlannerManager
    {
#ifdef EGO_RUNTIME_REGRESSION
        friend class ::EgoRuntimeRegression;
#endif
        // SECTION stable
    public:
        EGOPlannerManager();
        ~EGOPlannerManager();

        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        /* main planning interface */
        bool reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                           Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, bool flag_polyInit,
                           bool flag_randomPolyTraj, std::optional<rclcpp::Time> start_time=std::nullopt);
        bool EmergencyStop(Eigen::Vector3d stop_pos);
        bool brakeTrajectory(const LocalTrajData &previous,const rclcpp::Time &start_time);
        bool guideRecovery(const Eigen::Vector3d &start,const Eigen::Vector3d &velocity,
                           const Eigen::Vector3d &acceleration,const rclcpp::Time &start_time,
                           const Eigen::Vector3d &end_velocity=Eigen::Vector3d::Zero());
        bool guide_recovery_smooth_=false;
        void setGuideSeed(const std::vector<Eigen::Vector3d> &path,bool continue_previous=false) {
            guide_seed_=path;guide_continue_previous_=continue_previous;
        }
        bool hasGuideSeed() const {return guide_seed_.size()>1;}
        std::string last_plan_failure_;
        bool planGlobalTraj(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& start_vel,
                            const Eigen::Vector3d& start_acc,
                            const Eigen::Vector3d& end_pos, const Eigen::Vector3d& end_vel,
                            const Eigen::Vector3d& end_acc);
        bool planGlobalTrajWaypoints(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& start_vel,
                                     const Eigen::Vector3d& start_acc,
                                     const std::vector<Eigen::Vector3d>& waypoints, const Eigen::Vector3d& end_vel,
                                     const Eigen::Vector3d& end_acc);

        void initPlanModules(rclcpp::Node::SharedPtr& node, PlanningVisualization::Ptr vis = NULL);

        void deliverTrajToOptimizer() { bspline_optimizer_->setSwarmTrajs(&swarm_trajs_buf_); };

        void setDroneIdtoOpt() { bspline_optimizer_->setDroneId(pp_.drone_id); }

        double getSwarmClearance() { return bspline_optimizer_->getSwarmClearance(); }

        bool checkCollision(int drone_id);


        PlanParameters pp_;
        LocalTrajData local_data_;
        GlobalTrajData global_data_;
        GridMap::Ptr grid_map_;
        fast_planner::ObjPredictor::Ptr obj_predictor_;
        SwarmTrajData swarm_trajs_buf_;
        void rememberPeer(size_t id);
        const OneTrajDataOfSwarm *peerAt(size_t id,const rclcpp::Time &time) const;

    private:
        /* main planning algorithms & modules */
        rclcpp::Clock::SharedPtr clock_;
        PlanningVisualization::Ptr visualization_;

        // ros::Publisher obj_pub_; //zx-todo

        BsplineOptimizer::Ptr bspline_optimizer_;

        int continous_failures_count_{0};
        std::vector<Eigen::Vector3d> guide_seed_;
        double guide_max_deviation_{2.0};
        bool guide_continue_previous_{false};
        double optimization_budget_ms_{100.0};
        std::chrono::steady_clock::time_point validation_deadline_=std::chrono::steady_clock::time_point::max();
        SwarmTrajData previous_peer_trajs_;

        void updateTrajInfo(const UniformBspline& position_traj, const rclcpp::Time time_now);
        bool validateTrajectory(const UniformBspline &trajectory,const rclcpp::Time &start_time,bool guide);
        bool guideRecoveryImpl(const Eigen::Vector3d &start,const Eigen::Vector3d &velocity,
                               const Eigen::Vector3d &acceleration,const rclcpp::Time &start_time,
                               const Eigen::Vector3d &end_velocity);

        void reparamBspline(UniformBspline& bspline, vector<Eigen::Vector3d>& start_end_derivative, double ratio,
                            Eigen::MatrixXd& ctrl_pts, double& dt,
                            double& time_inc);

        bool refineTrajAlgo(UniformBspline& traj, vector<Eigen::Vector3d>& start_end_derivative, double ratio,
                            double& ts, Eigen::MatrixXd& optimal_control_points);

        // !SECTION stable

        // SECTION developing

    public:
        typedef unique_ptr<EGOPlannerManager> Ptr;

        // !SECTION
    };
} // namespace ego_planner

#endif
