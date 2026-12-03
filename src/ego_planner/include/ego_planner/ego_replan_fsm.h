#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <iostream>
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include <vector>
#include "visualization_msgs/msg/marker.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_msgs/msg/bool.hpp"

#include "bspline_opt/bspline_optimizer.h"
#include "plan_env/grid_map.h"
#include "traj_utils/msg/bspline.hpp"
#include "traj_utils/msg/multi_bsplines.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "traj_utils/msg/data_disp.hpp"
#include "ego_planner/planner_manager.h"
#include "path_searching/lateral_guide.h"
#include "ego_planner/route_reference.hpp"
#include "traj_utils/planning_visualization.h"

using std::vector;
#ifdef EGO_RUNTIME_REGRESSION
class EgoRuntimeRegression;
#endif

namespace ego_planner
{
    class EGOReplanFSM
    {
#ifdef EGO_RUNTIME_REGRESSION
        friend class ::EgoRuntimeRegression;
#endif
        /* ---------- flag ---------- */
        enum FSM_EXEC_STATE
        {
            INIT,
            WAIT_TARGET,
            GEN_NEW_TRAJ,
            REPLAN_TRAJ,
            EXEC_TRAJ,
            EMERGENCY_STOP,
            SEQUENTIAL_START
        };

        enum TARGET_TYPE
        {
            MANUAL_TARGET = 1,
            PRESET_TARGET = 2,
            REFENCE_PATH = 3
        };

        /* planning utils */
        EGOPlannerManager::Ptr planner_manager_;
        PlanningVisualization::Ptr visualization_;
        traj_utils::msg::DataDisp data_disp_;
        traj_utils::msg::MultiBsplines multi_bspline_msgs_buf_;

        /* parameters */
        int target_type_; // 1 mannual select, 2 hard code
        double no_replan_thresh_, replan_thresh_;
        double waypoints_[50][3];
        int waypoint_num_, wp_id_;
        double planning_horizen_, planning_horizen_time_;
        double replan_lead_time_=2.0;
        double handover_delay_=0.25,handover_max_delay_=1.0,planning_lead_=0.25;
        double failed_plan_speed_scale_=1.0;
        std::optional<rclcpp::Time> requested_start_;
        bool start_from_odometry_=false;
        bool force_odometry_start_=false;
        void trackerReplanCallback(const std_msgs::msg::UInt32::SharedPtr msg);
        rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr tracker_replan_sub_;
        bool handover_pending_=false;
        bool braking_active_=false;
        bool guide_recovery_active_=false;
        LocalTrajData handover_previous_;
        LocalTrajData *executingTrajectory(const rclcpp::Time &now);
        bool trajectoryPrefixSafe(const LocalTrajData &trajectory,double begin,double end) const;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr continuity_pub_;
        std::vector<double> runtime_planning_values_;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr planning_parameters_;
        void refreshPlanningParameters();
        double local_target_map_margin_xy_{1.0};
        double local_target_map_margin_z_{1.0};
        double emergency_time_;
        bool flag_realworld_experiment_;
        bool enable_fail_safe_;
        bool lateral_guide_enabled_{false};
        bool lateral_guide_handled_{false};
        int max_planning_trials_{10};
        ego_guidance::LateralGuide lateral_guide_;
        bool emergency_hold_active_{false};
        std::chrono::steady_clock::time_point next_plan_attempt_{};
        std::chrono::steady_clock::time_point recovery_free_since_{};
        double detour_execution_horizon_{8.0};

        /* planning data */
        bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_;
        FSM_EXEC_STATE exec_state_;
        int continously_called_times_{0};

        Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
        Eigen::Vector3d planning_measured_pos_=Eigen::Vector3d::Zero();
        std::optional<rclcpp::Time> odom_sample_time_;
        bool measuredPlanningPosition(const rclcpp::Time &now);
        Eigen::Quaterniond odom_orient_;

        Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
        Eigen::Vector3d end_pt_, end_vel_; // goal state
        Eigen::Vector3d local_target_pt_, local_target_vel_; // local target state
        std::vector<Eigen::Vector3d> wps_;
        int current_wp_;

        bool flag_escape_emergency_;

        /* ROS utils */
        rclcpp::Node::SharedPtr node_;
        rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_;

        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
        rclcpp::Subscription<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_sub_;
        rclcpp::Subscription<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trigger_sub_;

        rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr bspline_pub_;
        rclcpp::Publisher<traj_utils::msg::DataDisp>::SharedPtr data_disp_pub_;
        rclcpp::Publisher<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_pub_;
        rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_pub_;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr guide_pub_;

        /* helper functions */
        bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
        bool callEmergencyStop(Eigen::Vector3d stop_pos); // front-end and back-end method
        bool planFromGlobalTraj(int trial_times = 1);
        bool planFromCurrentTraj(int trial_times = 1);

        /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
        void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
        std::pair<int, FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
        void printFSMExecState();

        void readGivenWps();
        void planNextWaypoint(Eigen::Vector3d next_wp);
        bool getLocalTarget();
        bool getRouteLocalTarget();
        bool use_global_route_=false;
        bool require_execution_gate_=false,execution_enabled_=false;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr execution_sub_;
        void executionCallback(std_msgs::msg::Bool::ConstSharedPtr msg);
        RouteReference route_reference_;
        std::optional<Eigen::Vector3d> pending_route_goal_;
        rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr route_sub_;
        void routeCallback(const nav_msgs::msg::Path::ConstSharedPtr msg);

        /* ROS functions */
        void execFSMCallback();
        void checkCollisionCallback();
        void waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg);
        void triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg);
        void odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry>& msg);
        void swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines>& msg);
        void BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline>& msg);

        bool checkCollision();
        void publishSwarmTrajs(bool startup_pub);

    public:
        EGOReplanFSM() = default;

        ~EGOReplanFSM() = default;

        void init(rclcpp::Node::SharedPtr& node);

        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    };
} // namespace ego_planner

#endif
