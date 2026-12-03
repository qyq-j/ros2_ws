#include <ego_planner/ego_replan_fsm.h>

#include <memory>
#include <limits>
namespace ego_planner
{
    void EGOReplanFSM::init(rclcpp::Node::SharedPtr& node)
    {
        node_ = node;

        use_global_route_=node_->declare_parameter("fsm/use_global_route",false);
        require_execution_gate_=node_->declare_parameter("fsm/require_execution_gate",false);
        if(require_execution_gate_)execution_sub_=node_->create_subscription<std_msgs::msg::Bool>(
            "/ego/enabled",rclcpp::QoS(1).reliable().transient_local(),
            std::bind(&EGOReplanFSM::executionCallback,this,std::placeholders::_1));
        if(use_global_route_)route_sub_=node_->create_subscription<nav_msgs::msg::Path>(
            "/inspection_scene/active_route",rclcpp::QoS(1).reliable().transient_local(),
            std::bind(&EGOReplanFSM::routeCallback,this,std::placeholders::_1));
        current_wp_ = 0;
        exec_state_ = INIT;
        have_target_ = false;
        have_odom_ = false;
        have_recv_pre_agent_ = false;

        node_->declare_parameter("fsm/flight_type", -1);
        node_->declare_parameter("fsm/thresh_replan_time", -1.0);
        node_->declare_parameter("fsm/thresh_no_replan_meter", -1.0);
        node_->declare_parameter("fsm/planning_horizon", -1.0);
        node_->declare_parameter("fsm/planning_horizen_time", -1.0);
        // Keep every local EGO terminal point strictly inside the rolling GridMap.
        // This is essential when planning_horizon is larger than one of the map half extents
        // (most commonly Z during large altitude changes).
        node_->declare_parameter("fsm/local_target_map_margin_xy", 1.0);
        node_->declare_parameter("fsm/local_target_map_margin_z", 1.0);
        node_->declare_parameter("fsm/emergency_time", 1.0);
        node_->declare_parameter("fsm/realworld_experiment", false);
        node_->declare_parameter("fsm/fail_safe", true);

        node_->get_parameter("fsm/flight_type", target_type_);
        node_->get_parameter("fsm/thresh_replan_time", replan_thresh_);
        node_->get_parameter("fsm/thresh_no_replan_meter", no_replan_thresh_);
        node_->get_parameter("fsm/planning_horizon", planning_horizen_);
        node_->get_parameter("fsm/planning_horizen_time", planning_horizen_time_);
        node_->get_parameter("fsm/local_target_map_margin_xy", local_target_map_margin_xy_);
        node_->get_parameter("fsm/local_target_map_margin_z", local_target_map_margin_z_);
        local_target_map_margin_xy_ = std::max(0.10, local_target_map_margin_xy_);
        local_target_map_margin_z_ = std::max(0.10, local_target_map_margin_z_);
        node_->get_parameter("fsm/emergency_time", emergency_time_);
        node_->get_parameter("fsm/realworld_experiment", flag_realworld_experiment_);
        node_->get_parameter("fsm/fail_safe", enable_fail_safe_);
        lateral_guide_enabled_ = node_->declare_parameter("fsm/lateral_guide_enabled", false);
        max_planning_trials_ = static_cast<int>(std::clamp<int64_t>(
            node_->declare_parameter<int64_t>("fsm/max_planning_trials", 10), 1, 10));
        auto &guide = lateral_guide_.options;
        guide.resolution = node_->declare_parameter("fsm/lateral_guide_resolution", 0.5);
        guide.radius = node_->declare_parameter("fsm/lateral_guide_radius", 28.0);
        guide.clearance = node_->declare_parameter("fsm/lateral_guide_clearance", 0.25);
        guide.center_weight = node_->declare_parameter("fsm/corridor_center_weight",0.0);
        guide.centering.probe_range = node_->declare_parameter("fsm/corridor_probe_range",5.0);
        guide.centering.preferred_clearance = node_->declare_parameter("fsm/corridor_preferred_clearance",1.5);
        guide.budget_ms = node_->declare_parameter("fsm/lateral_guide_budget_ms", 30.0);
        guide.max_height_delta = node_->declare_parameter("fsm/lateral_guide_max_height_delta", 3.0);
        guide.max_climb = node_->declare_parameter("fsm/lateral_guide_max_climb", 0.0);
        guide.vertical_resolution = node_->declare_parameter("fsm/lateral_guide_vertical_resolution", 1.0);
        guide.vertical_weight = node_->declare_parameter("fsm/lateral_guide_vertical_weight", 1.8);
        guide.switch_confirmation_s = node_->declare_parameter("fsm/lateral_guide_switch_confirmation_s", 1.0);
        guide.shortcut_confirmation_s = node_->declare_parameter("fsm/shortcut_confirmation_s",1.0);
        guide.shortcut_min_gain = node_->declare_parameter("fsm/shortcut_min_gain",.75);
        guide.shortcut_min_ratio = node_->declare_parameter("fsm/shortcut_min_ratio",.05);
        detour_execution_horizon_=std::max(3.0,node_->declare_parameter("fsm/detour_execution_horizon",8.0));
        guide.radius=std::max(guide.radius,planning_horizen_+2.0);
        replan_lead_time_=node_->declare_parameter("fsm/replan_lead_time",2.0);
        handover_delay_=node_->declare_parameter("fsm/trajectory_handover_delay",.25);
        handover_max_delay_=node_->declare_parameter("fsm/trajectory_handover_max_delay",1.0);
        if(!std::isfinite(handover_delay_)||!std::isfinite(handover_max_delay_)||handover_delay_<.05||
           handover_max_delay_<handover_delay_||handover_max_delay_>2.0)
            throw std::invalid_argument("Require handover delay >=0.05s and delay <= max delay <=2s");
        planning_lead_=handover_delay_;
        continuity_pub_=node_->create_publisher<std_msgs::msg::String>("/ego/planning_status",rclcpp::QoS(1).transient_local());
        tracker_replan_sub_=node_->create_subscription<std_msgs::msg::UInt32>("/ego/replan_from_odometry",10,
            std::bind(&EGOReplanFSM::trackerReplanCallback,this,std::placeholders::_1));
        const std::vector<std::string> runtime_names={"fsm/planning_horizon","fsm/detour_execution_horizon","fsm/thresh_replan_time","fsm/replan_lead_time"};
        for(const auto &p:node_->get_parameters(runtime_names))runtime_planning_values_.push_back(p.as_double());
        planning_parameters_=node_->add_on_set_parameters_callback([this,runtime_names](const std::vector<rclcpp::Parameter> &parameters) {
            const auto current=node_->get_parameters(runtime_names);
            std::vector<double> values;for(const auto &p:current)values.push_back(p.as_double());
            rcl_interfaces::msg::SetParametersResult result;result.successful=true;
            bool changed=false;
            for(const auto &p:parameters)for(size_t i=0;i<runtime_names.size();++i)if(p.get_name()==runtime_names[i]) {
                if(p.get_type()!=rclcpp::ParameterType::PARAMETER_DOUBLE) {result.successful=false;result.reason="Planning values must be doubles";return result;}
                values[i]=p.as_double();changed=true;
            }
            if(!changed)return result;
            for(double value:values)if(!std::isfinite(value))result.successful=false;
            result.successful=result.successful&&values[0]>=5&&values[0]<=60&&values[1]>=3&&values[1]<=values[0]&&
                values[2]>=.1&&values[2]<=5&&values[3]>=.2&&values[3]<=10;
            if(!result.successful)result.reason="Require horizon 5..60m, detour 3..horizon m, replan 0.1..5s, lead 0.2..10s";
            return result;
        });
        guide_pub_ = node_->create_publisher<nav_msgs::msg::Path>("/ego/detour_guide", rclcpp::QoS(1).transient_local());

        have_trigger_ = !flag_realworld_experiment_;

        node_->declare_parameter("fsm/waypoint_num", -1);
        node_->get_parameter("fsm/waypoint_num", waypoint_num_);

        for (int i = 0; i < waypoint_num_; i++)
        {
            node_->declare_parameter("fsm/waypoint" + to_string(i) + "_x", -1.0);
            node_->declare_parameter("fsm/waypoint" + to_string(i) + "_y", -1.0);
            node_->declare_parameter("fsm/waypoint" + to_string(i) + "_z", -1.0);

            node_->get_parameter("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0]);
            node_->get_parameter("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1]);
            node_->get_parameter("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2]);
        }

        /* initialize main modules */
        visualization_ = std::make_shared<PlanningVisualization>(node_);

        planner_manager_ = std::make_unique<EGOPlannerManager>();

        planner_manager_->initPlanModules(node_, visualization_);

        planner_manager_->deliverTrajToOptimizer(); // store trajectories
        planner_manager_->setDroneIdtoOpt();

        /* callback*/
        exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                               std::bind(&EGOReplanFSM::execFSMCallback, this));

        safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                                 std::bind(&EGOReplanFSM::checkCollisionCallback, this));

        // odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        //     "odom_world",
        //     1,
        //     [this](const std::shared_ptr<const nav_msgs::msg::Odometry>& msg)
        //     {
        //         this->odometryCallback(msg);
        //     });
        odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            "odom_world",
            rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
            [this](const std::shared_ptr<const nav_msgs::msg::Odometry>& msg)
            {
                this->odometryCallback(msg);
            });
        // std::bind(&EGOReplanFSM::odometryCallback, this, std::placeholders::_1));

        if (planner_manager_->pp_.drone_id >= 1)
        {
            const string sub_topic_name = "/drone_" + std::to_string(planner_manager_->pp_.drone_id - 1) +
                "_planning/swarm_trajs";
            swarm_trajs_sub_ = node_->create_subscription<traj_utils::msg::MultiBsplines>(
                sub_topic_name,
                10,
                [this](const std::shared_ptr<const traj_utils::msg::MultiBsplines>& msg)
                {
                    this->swarmTrajsCallback(msg);
                });
        }

        // ros2 中topic名字中不能出现负号，单机id是-1需要处理
        // string pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
        string pub_topic_name;
        if (planner_manager_->pp_.drone_id <= -1)
        {
            RCLCPP_INFO(node_->get_logger(), "single drone:%d", planner_manager_->pp_.drone_id);
            pub_topic_name = "/drone_single_planning/swarm_trajs";
        }
        else
        {
            pub_topic_name = "/drone_" + std::to_string(planner_manager_->pp_.drone_id) + "_planning/swarm_trajs";
        }

        swarm_trajs_pub_ = node_->create_publisher<traj_utils::msg::MultiBsplines>(pub_topic_name, 10);

        broadcast_bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>(
            "planning/broadcast_bspline_from_planner", 10);
        broadcast_bspline_sub_ = node_->create_subscription<traj_utils::msg::Bspline>(
            "planning/broadcast_bspline_to_planner",
            100,
            [this](const std::shared_ptr<const traj_utils::msg::Bspline>& msg)
            {
                this->BroadcastBsplineCallback(msg);
            });

        bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/bspline", 10);
        data_disp_pub_ = node_->create_publisher<traj_utils::msg::DataDisp>("planning/data_display", 100);

        if (target_type_ == MANUAL_TARGET)
        {
            waypoint_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                "/goal_pose",
                1,
                [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg)
                {
                    this->waypointCallback(msg);
                });
        }
        else if (target_type_ == PRESET_TARGET)
        {
            trigger_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                "/traj_start_trigger",
                1,
                [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg)
                {
                    this->triggerCallback(msg);
                });

            RCLCPP_INFO(node_->get_logger(), "Wait for 1 second.");
            int count = 0;
            while (rclcpp::ok() && count++ < 1000)
            {
                spin_some(node_);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }

            RCLCPP_WARN(node_->get_logger(), "Waiting for trigger from [n3ctrl] from RC");

            while (rclcpp::ok() && (!have_odom_ || !have_trigger_))
            {
                spin_some(node_);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }

            readGivenWps();
        }
        else
            cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
    }

    void EGOReplanFSM::readGivenWps()

    {
        if (waypoint_num_ <= 0)
        {
            RCLCPP_ERROR(node_->get_logger(), "Wrong waypoint_num_ = %d", waypoint_num_);
            return;
        }

        wps_.resize(waypoint_num_);
        for (int i = 0; i < waypoint_num_; i++)
        {
            wps_[i](0) = waypoints_[i][0];
            wps_[i](1) = waypoints_[i][1];
            wps_[i](2) = waypoints_[i][2];
        }

        // 用 visualization_->displayGoalPoint() 方法对waypoint进行可视化
        for (size_t i = 0; i < (size_t)waypoint_num_; i++)
        {
            visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        // plan first global waypoint
        wp_id_ = 0;
        planNextWaypoint(wps_[wp_id_]);
    }

    void EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
    {
        if(use_global_route_&&!route_reference_.matches(next_wp)) {
            pending_route_goal_=next_wp;
            RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),1000,"Waiting for map-planned route to the active inspection goal");
            return;
        }
        pending_route_goal_.reset();
        bool success = false;
        success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), next_wp,
                                                   Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

        if (success)
        {
            end_pt_ = next_wp;

            constexpr double step_size_t = 0.1;
            int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
            vector<Eigen::Vector3d> gloabl_traj(i_end);
            for (int i = 0; i < i_end; i++)
            {
                gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
            }

            end_vel_.setZero();
            have_target_ = true;
            have_new_target_ = true;

            /*** FSM状态转换 ***
             * Never call spin_some(node_) from a subscription callback after the node
             * has been added to rclcpp::spin(). Doing so throws
             * "node has already been added to an executor".
             * A new target received while GEN_NEW_TRAJ/REPLAN_TRAJ is already running
             * is simply latched; the next FSM tick uses the updated global trajectory.
             */
            if (exec_state_ == WAIT_TARGET)
            {
                changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
            }
            else if (exec_state_ == EXEC_TRAJ)
            {
                changeFSMExecState(REPLAN_TRAJ, "TRIG");
            }
            else
            {
                RCLCPP_DEBUG(node_->get_logger(),
                             "New target latched while FSM state=%d; no nested executor spin",
                             static_cast<int>(exec_state_));
            }

            visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
        }
        else
        {
            RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory!");
        }
    }

    void EGOReplanFSM::executionCallback(std_msgs::msg::Bool::ConstSharedPtr msg) {
        const bool enabled=msg&&msg->data;
        if(execution_enabled_&&!enabled) {
            have_target_=false;pending_route_goal_.reset();force_odometry_start_=true;
            requested_start_.reset();handover_pending_=false;
            // Keep the sequence counter monotonic. Reusing ID 1 after a pause
            // can collide with the tracker's retired-trajectory protection.
            braking_active_=false;guide_recovery_active_=false;
            lateral_guide_.reset();changeFSMExecState(WAIT_TARGET,"EXECUTION_PAUSED");
        }
        execution_enabled_=enabled;
    }

    void EGOReplanFSM::routeCallback(const nav_msgs::msg::Path::ConstSharedPtr msg) {
        if(!msg||msg->header.frame_id!="ego_map"||msg->poses.size()<2||msg->poses.size()>10000)return;
        std::vector<Eigen::Vector3d> points;
        for(const auto &p:msg->poses)points.emplace_back(p.pose.position.x,p.pose.position.y,p.pose.position.z);
        if(!route_reference_.assign(points,require_execution_gate_&&force_odometry_start_))return;
        if(pending_route_goal_&&route_reference_.matches(*pending_route_goal_))planNextWaypoint(*pending_route_goal_);
    }

    void EGOReplanFSM::triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped>&)
    {
        have_trigger_ = true;
        cout << "Triggered!" << endl;
        init_pt_ = odom_pos_;
    }

    void EGOReplanFSM::waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg)
    {
        if (msg->pose.position.z < -0.1)
            return;

        const Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);

        // Ignore duplicate manual goals while the same target is already active.
        // This prevents an upstream periodic publisher from forcing unnecessary
        // global replans and makes the planner robust even if a bridge misbehaves.
        if (have_target_ && (end_wp - end_pt_).norm() < 1e-3)
            return;

        cout << "Triggered!" << endl;
        init_pt_ = odom_pos_;
        planNextWaypoint(end_wp);
    }

    void EGOReplanFSM::odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry>& msg)
    {
        if(!msg||msg->header.stamp.sec<0||msg->header.stamp.nanosec>=1000000000U) {have_odom_=false;return;}
        odom_pos_(0) = msg->pose.pose.position.x;
        odom_pos_(1) = msg->pose.pose.position.y;
        odom_pos_(2) = msg->pose.pose.position.z;

        odom_vel_(0) = msg->twist.twist.linear.x;
        odom_vel_(1) = msg->twist.twist.linear.y;
        odom_vel_(2) = msg->twist.twist.linear.z;

        // odom_acc_ = estimateAcc( msg );

        odom_orient_.w() = msg->pose.pose.orientation.w;
        odom_orient_.x() = msg->pose.pose.orientation.x;
        odom_orient_.y() = msg->pose.pose.orientation.y;
        odom_orient_.z() = msg->pose.pose.orientation.z;

        have_odom_ = odom_pos_.allFinite()&&odom_vel_.allFinite();
        odom_sample_time_.reset();
        if(msg->header.stamp.sec||msg->header.stamp.nanosec)
            odom_sample_time_=rclcpp::Time(msg->header.stamp,node_->get_clock()->get_clock_type());
    }

    bool EGOReplanFSM::measuredPlanningPosition(const rclcpp::Time &now)
    {
        const double age=odom_sample_time_?(now-*odom_sample_time_).seconds():0.0;
        if(!have_odom_||age<-.1||age>.2) {
            planner_manager_->last_plan_failure_="ODOMETRY_STALE";
            std_msgs::msg::String status;status.data="success=0 mode=ROUTE reason=ODOMETRY_STALE odom_age_s="+std::to_string(age);
            continuity_pub_->publish(status);
            return false;
        }
        planning_measured_pos_=odom_pos_+odom_vel_*std::max(0.0,age);
        return true;
    }

    void EGOReplanFSM::BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline>& msg)
    {
        if(!msg||msg->drone_id<0||msg->drone_id>255||msg->order!=3||msg->pos_pts.size()<6||msg->knots.size()!=msg->pos_pts.size()+4)return;
        const size_t id = msg->drone_id;
        if (static_cast<int>(id) == planner_manager_->pp_.drone_id)
            return;

        const auto msg_time = rclcpp::Time(msg->start_time, node_->get_clock()->get_clock_type());
        const double time_difference = (node_->now() - msg_time).seconds();
        if (time_difference > 0.25 || time_difference < -handover_max_delay_-.1)
        {
            // ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs", msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
            RCLCPP_ERROR(node_->get_logger(), "Time difference is too large! Local - Remote Agent %d = %fs",
                         msg->drone_id, time_difference);
            return;
        }

        // 路径缓冲区初始化
        if (planner_manager_->swarm_trajs_buf_.size() <= id)
        {
            for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
            {
                OneTrajDataOfSwarm blank;
                blank.drone_id = -1;
                planner_manager_->swarm_trajs_buf_.push_back(blank);
            }
        }

        /* Test distance to the agent */
        Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
        Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
        Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
        Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
        if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
        {
            planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
            return; // if the current drone is too far to the received agent.
        }

        /* Store data */
        Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
        Eigen::VectorXd knots(msg->knots.size());
        for (size_t j = 0; j < msg->knots.size(); ++j)
        {
            knots(j) = msg->knots[j];
        }
        for (size_t j = 0; j < msg->pos_pts.size(); ++j)
        {
            pos_pts(0, j) = msg->pos_pts[j].x;
            pos_pts(1, j) = msg->pos_pts[j].y;
            pos_pts(2, j) = msg->pos_pts[j].z;
        }

        planner_manager_->rememberPeer(id);
        planner_manager_->swarm_trajs_buf_[id].drone_id = id;

        // 计算路径持续时间
        if (msg->order % 2)
        {
            double cutback = (double)msg->order / 2 + 1.5;
            planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
        }
        else
        {
            double cutback = (double)msg->order / 2 + 1.5;
            planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->
                knots[msg->knots.size() - ceil(cutback)]) / 2;
        }

        // 生成bspline并存储
        UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
        pos_traj.setKnot(knots);
        planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

        planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.
            evaluateDeBoorT(0);

        planner_manager_->swarm_trajs_buf_[id].start_time_ = msg_time;

        /* Check Collision */
        if (planner_manager_->checkCollision(id))
        {
            changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
        }
    }

    void EGOReplanFSM::swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines>& msg)
    {
        multi_bspline_msgs_buf_.traj.clear();
        multi_bspline_msgs_buf_ = *msg;

        if (!have_odom_)
        {
            RCLCPP_ERROR(node_->get_logger(), "swarmTrajsCallback(): no odom!, return.");
            return;
        }

        if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
        {
            RCLCPP_ERROR(node_->get_logger(), "Wrong trajectory size!msg->traj.size()=%d, msg->drone_id_from+1=%d",
                         (int)msg->traj.size(), msg->drone_id_from + 1);
            return;
        }

        if (msg->traj[0].order != 3) // only support B-spline order equals 3.
        {
            RCLCPP_ERROR(node_->get_logger(), "Only support B-spline order equals 3.");
            return;
        }

        // Step 1. receive the trajectories
        for(size_t i=0;i<planner_manager_->swarm_trajs_buf_.size();++i)planner_manager_->rememberPeer(i);
        planner_manager_->swarm_trajs_buf_.clear();
        planner_manager_->swarm_trajs_buf_.resize(msg->traj.size());

        // 处理每条路径
        for (size_t i = 0; i < msg->traj.size(); i++)
        {
            Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
            Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
            Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
            Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
            if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
            {
                planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
                continue;
            }

            // 存储路径控制点和节点
            Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
            Eigen::VectorXd knots(msg->traj[i].knots.size());
            for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
            {
                knots(j) = msg->traj[i].knots[j];
            }
            for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
            {
                pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
                pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
                pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
            }

            planner_manager_->swarm_trajs_buf_[i].drone_id = i;

            // 计算路径持续时间
            if (msg->traj[i].order % 2)
            {
                double cutback = static_cast<double>(msg->traj[i].order) / 2 + 1.5;
                planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() -
                    ceil(cutback)];
            }
            else
            {
                double cutback = static_cast<double>(msg->traj[i].order) / 2 + 1.5;
                planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() -
                    floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
            }

            // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
            UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
            pos_traj.setKnot(knots);
            planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

            planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.
                evaluateDeBoorT(0);

            planner_manager_->swarm_trajs_buf_[i].start_time_ = rclcpp::Time(
                msg->traj[i].start_time, node_->get_clock()->get_clock_type());
        }

        have_recv_pre_agent_ = true;
    }

    void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
    {
        if (new_state == exec_state_)
            continously_called_times_++;
        else
            continously_called_times_ = 1;

        static string state_str[8] = {
            "INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"
        };
        int pre_s = int(exec_state_);
        exec_state_ = new_state;
        cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
    }

    std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
    {
        return std::pair(continously_called_times_, exec_state_);
    }

    void EGOReplanFSM::printFSMExecState()
    {
        static string state_str[8] = {
            "INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"
        };

        cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
    }

    void EGOReplanFSM::execFSMCallback()
    {
        if(require_execution_gate_&&!execution_enabled_)return;
        refreshPlanningParameters();
        const auto steady_now=std::chrono::steady_clock::now();
        if(exec_state_==GEN_NEW_TRAJ||exec_state_==REPLAN_TRAJ) {
            if(steady_now<next_plan_attempt_)return;
            next_plan_attempt_=steady_now+std::chrono::milliseconds(200);
        }
        exec_timer_->cancel(); // To avoid blockage

        static int fsm_num = 0;
        fsm_num++;
        if (fsm_num == 100)
        {
            printFSMExecState();
            if (!have_odom_)
                cout << "no odom." << endl;
            if (!have_target_)
                cout << "wait for goal or trigger." << endl;
            fsm_num = 0;
        }

        switch (exec_state_)
        {
        case INIT:
            {
                if (!have_odom_)
                {
                    goto force_return;
                }
                changeFSMExecState(WAIT_TARGET, "FSM");
                break;
            }

        case WAIT_TARGET:
            {
                if (!have_target_ || !have_trigger_)
                    goto force_return;
                changeFSMExecState(SEQUENTIAL_START, "FSM");
                break;
            }

        case SEQUENTIAL_START: // for swarm
            {
                if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 &&
                    have_recv_pre_agent_))
                {
                    if (have_odom_ && have_target_ && have_trigger_)
                    {
                        bool success = planFromGlobalTraj(10); // zx-todo
                        if (success)
                        {
                            changeFSMExecState(EXEC_TRAJ, "FSM");

                            publishSwarmTrajs(true);
                        }
                        else
                        {
                            RCLCPP_ERROR(node_->get_logger(), "Failed to generate the first trajectory!!!");
                            changeFSMExecState(SEQUENTIAL_START, "FSM");
                        }
                    }
                    else
                    {
                        RCLCPP_ERROR(node_->get_logger(), "No odom or no target! have_odom_=%d, have_target_=%d",
                                     have_odom_, have_target_);
                    }
                }

                break;
            }

        case GEN_NEW_TRAJ:
            {
                bool success = planFromGlobalTraj(10); // zx-todo
                if (success)
                {
                    changeFSMExecState(EXEC_TRAJ, "FSM");
                    flag_escape_emergency_ = true;
                    publishSwarmTrajs(false);
                }
                else
                {
                    changeFSMExecState(GEN_NEW_TRAJ, "FSM");
                }
                break;
            }

        case REPLAN_TRAJ:
            {
                if (planFromCurrentTraj(1))
                {
                    changeFSMExecState(EXEC_TRAJ, "FSM");
                    publishSwarmTrajs(false);
                }
                else
                {
                    changeFSMExecState(REPLAN_TRAJ, "FSM");
                }

                break;
            }

        case EXEC_TRAJ:
            {
                /* determine if need to replan */
                LocalTrajData* info = &planner_manager_->local_data_;
                rclcpp::Time time_now = node_->now();
                if(handover_pending_&&time_now<info->start_time_)break;
                handover_pending_=false;
                const double effective_replan=std::max(.02,replan_thresh_-planning_lead_);
                double t_cur = (time_now - info->start_time_).seconds();
                t_cur = std::clamp(t_cur,0.0,info->duration_);

                Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

                /* && (end_pt_ - pos).norm() < 0.5 */
                if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
                    (wp_id_ < waypoint_num_ - 1) &&
                    (end_pt_ - pos).norm() < no_replan_thresh_)
                {
                    wp_id_++;
                    planNextWaypoint(wps_[wp_id_]);
                }
                else if ((local_target_pt_ - end_pt_).norm() < 1e-3) // close to the global target
                {
                    if (t_cur > info->duration_ - 1e-2 && (odom_pos_-end_pt_).norm()<no_replan_thresh_)
                    {
                        have_target_ = false;
                        have_trigger_ = false;

                        if (target_type_ == TARGET_TYPE::PRESET_TARGET)
                        {
                            wp_id_ = 0;
                            planNextWaypoint(wps_[wp_id_]);
                        }

                        changeFSMExecState(WAIT_TARGET, "FSM");
                        goto force_return;
                    }
                    else if ((end_pt_ - odom_pos_).norm() > no_replan_thresh_ && t_cur > effective_replan)
                    {
                        changeFSMExecState(REPLAN_TRAJ, "FSM");
                    }
                }
                else if (t_cur > effective_replan ||
                         (t_cur>=std::min(.25,replan_thresh_) && info->duration_-t_cur<=
                            std::max(replan_lead_time_,planning_lead_+odom_vel_.norm()/
                                std::max(.1,planner_manager_->pp_.max_acc_)+.3)))
                {
                    // Refill a short/map-limited trajectory before it runs out,
                    // even when the regular replan interval is configured longer.
                    changeFSMExecState(REPLAN_TRAJ, "FSM");
                }

                break;
            }

        case EMERGENCY_STOP:
            {
                if (flag_escape_emergency_) // Avoiding repeated calls
                {
                    callEmergencyStop(odom_pos_);
                    emergency_hold_active_=true;
                    recovery_free_since_={};
                }
                else
                {
                    const bool free= !planner_manager_->grid_map_->getOdomDepthTimeout() &&
                        planner_manager_->grid_map_->getInflateOccupancy(odom_pos_)==0;
                    if(!free)recovery_free_since_={};
                    else if(recovery_free_since_==std::chrono::steady_clock::time_point{})recovery_free_since_=steady_now;
                    if (enable_fail_safe_ && free && odom_vel_.norm() < 0.1 &&
                        steady_now-recovery_free_since_>=std::chrono::milliseconds(500)) {
                        // A stopped vehicle may have drifted away from the old
                        // hold point. Re-anchor that stationary hold once, after
                        // stable free-space confirmation; otherwise an occupied
                        // obsolete hold can reject every future handover forever.
                        const auto &held=planner_manager_->local_data_;
                        if((held.position_traj_.evaluateDeBoorT(0)-odom_pos_).norm()>.05)
                            callEmergencyStop(odom_pos_);
                        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
                    }
                }

                flag_escape_emergency_ = false;
                break;
            }
        }

        data_disp_.header.stamp = node_->now();
        data_disp_pub_->publish(data_disp_);

    force_return:;
        // exec_timer_.start();
        if (exec_timer_ && exec_timer_->is_canceled())
        {
            // 取消状态下无需重新创建，可以复用现有计时器
            exec_timer_->reset();
        }
    }

    bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) // zx-todo
    {
        if(!measuredPlanningPosition(node_->now()))return false;
        requested_start_=node_->now()+rclcpp::Duration::from_seconds(planning_lead_);
        start_from_odometry_=true;
        start_pt_ = planning_measured_pos_+odom_vel_*planning_lead_;
        start_vel_ = odom_vel_;
        start_acc_.setZero();

        bool flag_random_poly_init;
        if (timesOfConsecutiveStateCalls().first == 1)
            flag_random_poly_init = false;
        else
            flag_random_poly_init = true;

        for (int i = 0; i < std::min(trial_times, max_planning_trials_); i++)
        {
            if (callReboundReplan(true, flag_random_poly_init))
            {
                return true;
            }
            if (lateral_guide_handled_||planner_manager_->last_plan_failure_=="HANDOVER_DEADLINE_MISSED") break;
        }
        return false;
    }

    void EGOReplanFSM::trackerReplanCallback(const std_msgs::msg::UInt32::SharedPtr msg)
    {
        if(!msg||!have_target_||planner_manager_->local_data_.traj_id_>static_cast<int64_t>(msg->data))return;
        force_odometry_start_=true;
        if(exec_state_==EXEC_TRAJ||exec_state_==REPLAN_TRAJ) {
            next_plan_attempt_={};
            changeFSMExecState(REPLAN_TRAJ,"TRACKER_RESYNC");
        }
    }

    bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
    {
        // ros::Time time_now = ros::Time::now();
        auto time_now = node_->now();
        if(!measuredPlanningPosition(time_now))return false;
        LocalTrajData* info=executingTrajectory(time_now);
        const double remaining=(info->start_time_+rclcpp::Duration::from_seconds(info->duration_)-time_now).seconds();
        // Keep the measured compute/transport budget even near the old endpoint.
        // Compressing it to 50 ms caused a deadline/retry loop after exhaustion.
        const double lead=planning_lead_;
        requested_start_=time_now+rclcpp::Duration::from_seconds(lead);
        // double t_cur = (time_now - info->start_time_).toSec();
        double t_cur = std::clamp((*requested_start_ - info->start_time_).seconds(), 0.0, info->duration_);

        start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
        start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
        start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);
        // A blocked aircraft can lag the reference. Replan from its actual state
        // rather than repeatedly starting a new trajectory ahead of the vehicle.
        const double current_t=std::clamp((time_now-info->start_time_).seconds(),0.0,info->duration_);
        const auto reference_now=info->position_traj_.evaluateDeBoorT(current_t);
        const double tracking_error=(reference_now-planning_measured_pos_).norm();
        Eigen::Vector3d direction=info->velocity_traj_.evaluateDeBoorT(current_t);
        if(direction.norm()<.2)direction=odom_vel_;
        const bool ahead=direction.norm()>.2 &&
            (planning_measured_pos_-reference_now).dot(direction.normalized())>std::max(.35,odom_vel_.norm()*.05);
        const bool reanchored=force_odometry_start_||ahead||remaining<=lead+.02||tracking_error>std::max(1.0,odom_vel_.norm()*.25) ||
            (t_cur>=info->duration_-1e-2 && tracking_error>no_replan_thresh_);
        if (reanchored) {
            start_pt_ = planning_measured_pos_+odom_vel_*lead; start_vel_ = odom_vel_; start_acc_.setZero();
        }
        start_from_odometry_=reanchored;

        bool success = callReboundReplan(reanchored, false);

        if (!success)
        {
            if(planner_manager_->last_plan_failure_=="HANDOVER_DEADLINE_MISSED")return false;
            if (lateral_guide_handled_) return false;
            success = callReboundReplan(true, false);
            if (!success)
            {
                for (int i = 0; i < trial_times; i++)
                {
                    success = callReboundReplan(true, true);
                    if (success)
                        break;
                }
                if (!success)
                {
                    return false;
                }
            }
        }

        return true;
    }

    void EGOReplanFSM::checkCollisionCallback()
    {
        if(require_execution_gate_&&!execution_enabled_)return;
        LocalTrajData* info = &planner_manager_->local_data_;
        auto map = planner_manager_->grid_map_;

        // A stop spline has intentionally zero velocity. Rechecking that held
        // point as a new flight trajectory can otherwise alternate STOP/GEN at
        // 20 Hz, continually changing the hold point and preventing recovery.
        if (exec_state_ == WAIT_TARGET || exec_state_==EMERGENCY_STOP || emergency_hold_active_ ||
            info->traj_id_<=0)
            return;

        /* ---------- check lost of depth ---------- */
        if (map->getOdomDepthTimeout())
        {
            RCLCPP_ERROR(node_->get_logger(), "Depth Lost! EMERGENCY_STOP");

            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
            return;
        }
        if(handover_pending_) {
            const auto now=node_->now();
            if(now<info->start_time_) {
                const double begin=std::max(0.0,(now-handover_previous_.start_time_).seconds());
                const double end=(info->start_time_-handover_previous_.start_time_).seconds();
                if(!trajectoryPrefixSafe(handover_previous_,begin,end)) {
                    flag_escape_emergency_=true;
                    changeFSMExecState(EMERGENCY_STOP,"HANDOVER_PREFIX_COLLISION");return;
                }
            } else handover_pending_=false;
        }

        /* ---------- check trajectory ---------- */
        constexpr double time_step = 0.01;
        // double t_cur = (ros::Time::now() - info->start_time_).toSec();
        double t_cur = std::clamp((node_->now() - info->start_time_).seconds(),0.0,info->duration_);

        const double CLEARANCE = 1.0 * planner_manager_->getSwarmClearance();
        // double t_cur_global = ros::Time::now().toSec();

        double t_2_3 = info->duration_ * 2 / 3;
        for (double t = t_cur; t < info->duration_; t += time_step)
        {
            if (t_cur < t_2_3 && t >= t_2_3)
                // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
                break;

            bool occ = false;
            occ |= map->getInflateOccupancy(info->position_traj_.evaluateDeBoorT(t));

            for (size_t id = 0; id < planner_manager_->swarm_trajs_buf_.size(); id++)
            {
                const auto absolute=info->start_time_+rclcpp::Duration::from_seconds(t);
                const auto *peer=planner_manager_->peerAt(id,absolute);
                if(!peer||peer->drone_id==planner_manager_->pp_.drone_id)continue;
                const double t_X=std::clamp((absolute-peer->start_time_).seconds(),0.0,peer->duration_);
                const auto swarm_predicted=peer->position_traj_.evaluateDeBoorT(t_X);
                const double dist=(info->position_traj_.evaluateDeBoorT(t)-swarm_predicted).norm();

                if (dist < CLEARANCE)
                {
                    occ = true;
                    break;
                }
            }

            if (occ)
            {
                const auto now=std::chrono::steady_clock::now();
                const bool may_attempt=now>=next_plan_attempt_;
                if(may_attempt)next_plan_attempt_=now+std::chrono::milliseconds(200);
                if (may_attempt && planFromCurrentTraj())
                {
                    changeFSMExecState(EXEC_TRAJ, "SAFETY");
                    publishSwarmTrajs(false);
                }
                else
                {
                    if (t - t_cur < emergency_time_) // 0.8s of emergency time
                    {
                        RCLCPP_WARN(node_->get_logger(), "Suddenly discovered obstacles. emergency stop! time=%f",
                                    t - t_cur);

                        changeFSMExecState(EMERGENCY_STOP, "SAFETY");
                    }
                    else
                    {
                        RCLCPP_WARN(node_->get_logger(), "current traj in collision, replan.");
                        changeFSMExecState(REPLAN_TRAJ, "SAFETY");
                    }
                }
                break;
            }
        }
    }

    LocalTrajData *EGOReplanFSM::executingTrajectory(const rclcpp::Time &now)
    {
        if(handover_pending_&&now<planner_manager_->local_data_.start_time_)return &handover_previous_;
        handover_pending_=false;return &planner_manager_->local_data_;
    }

    bool EGOReplanFSM::trajectoryPrefixSafe(const LocalTrajData &trajectory,double begin,double end) const
    {
        if(trajectory.traj_id_<=0)return true;
        const double step=std::min(.02,planner_manager_->grid_map_->getResolution()/(2*std::max(.1,planner_manager_->pp_.max_vel_)));
        for(double t=begin;t<=end+step;t+=step) {
            const double sample=std::clamp(t,0.0,trajectory.duration_);
            const auto p=trajectory.position_traj_.evaluateDeBoorT(sample);
            if(!p.allFinite()||planner_manager_->grid_map_->getInflateOccupancy(p)!=0)return false;
            for(size_t id=0;id<planner_manager_->swarm_trajs_buf_.size();++id) {
                const auto absolute=trajectory.start_time_+rclcpp::Duration::from_seconds(sample);
                const auto *peer=planner_manager_->peerAt(id,absolute);
                if(!peer||peer->drone_id==planner_manager_->pp_.drone_id)continue;
                const double peer_t=std::clamp((absolute-peer->start_time_).seconds(),0.0,peer->duration_);
                if((p-peer->position_traj_.evaluateDeBoorT(peer_t)).norm()<planner_manager_->getSwarmClearance())return false;
            }
        }
        return true;
    }

    bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
    {
        const auto begin=node_->now();
        const auto wall_begin=std::chrono::steady_clock::now();
        const LocalTrajData previous=*executingTrajectory(begin);
        bool plan_and_refine_success=false;
        bool used_guide_recovery=false;
        std::string guide_recovery_cause;
        auto &manager=*planner_manager_;
        if(manager.grid_map_->getOdomDepthTimeout())manager.last_plan_failure_="MAP_INPUT_STALE";
        else if(!getLocalTarget()) {
            if(manager.last_plan_failure_.empty()||manager.last_plan_failure_=="OPTIMIZATION_FAILED")
                manager.last_plan_failure_="GUIDE_OR_LOCAL_TARGET_UNAVAILABLE";
        }
        else {
            const bool prefix_safe=[&]() {
                if(!requested_start_)return true;
                if(!start_from_odometry_)return trajectoryPrefixSafe(previous,
                    std::max(0.0,(begin-previous.start_time_).seconds()),
                    (*requested_start_-previous.start_time_).seconds());
                const double lead=(*requested_start_-begin).seconds();
                if(lead<=0)return true; // The manager rejects the missed deadline.
                // Re-anchoring must also check the measured-state prediction;
                // checking only the old endpoint can miss an intervening obstacle.
                LocalTrajData prediction;prediction.traj_id_=1;prediction.start_time_=begin;
                Eigen::MatrixXd points(3,6);
                for(int i=0;i<6;++i)points.col(i)=planning_measured_pos_+(start_pt_-planning_measured_pos_)*(i-1)/3.0;
                prediction.position_traj_=UniformBspline(points,3,lead/3.0);
                prediction.duration_=lead;
                return trajectoryPrefixSafe(prediction,0,lead);
            }();
            if(!prefix_safe)manager.last_plan_failure_="HANDOVER_PREFIX_COLLISION";
            else {
                plan_and_refine_success=manager.reboundReplan(start_pt_,start_vel_,start_acc_,local_target_pt_,local_target_vel_,
                    have_new_target_||flag_use_poly_init,flag_randomPolyTraj,requested_start_);
                // A committed passage must not get stuck retrying an obsolete
                // warm start. Refit from that SAME checked guide, without a side switch.
                if(!plan_and_refine_success&&manager.hasGuideSeed()&&!flag_use_poly_init&&
                   manager.last_plan_failure_!="HANDOVER_DEADLINE_MISSED"&&
                   (!requested_start_||(*requested_start_-node_->now()).seconds()>.06))
                    plan_and_refine_success=manager.reboundReplan(start_pt_,start_vel_,start_acc_,local_target_pt_,local_target_vel_,true,false,requested_start_);
                if(!plan_and_refine_success&&manager.hasGuideSeed()&&requested_start_&&
                   manager.last_plan_failure_!="HANDOVER_DEADLINE_MISSED") {
                    guide_recovery_cause=manager.last_plan_failure_;
                    used_guide_recovery=manager.guideRecovery(start_pt_,start_vel_,start_acc_,*requested_start_,local_target_vel_);
                    plan_and_refine_success=used_guide_recovery;
                    if(used_guide_recovery) {
                        local_target_pt_=manager.local_data_.position_traj_.evaluateDeBoorT(manager.local_data_.duration_);
                        local_target_vel_=manager.local_data_.velocity_traj_.evaluateDeBoorT(manager.local_data_.duration_);
                    }
                }
            }
        }
        const bool route_success=plan_and_refine_success;
        if(route_success)lateral_guide_.acceptShortcut();
        if(!route_success&&lateral_guide_.rejectShortcut())
            RCLCPP_INFO(node_->get_logger(),"Shortcut not executable; restore the previous passage for the next checked attempt");
        const std::string route_failure=used_guide_recovery?guide_recovery_cause:manager.last_plan_failure_;
        if(route_success) {braking_active_=false;guide_recovery_active_=used_guide_recovery;force_odometry_start_=false;}
        else if(!braking_active_&&!start_from_odometry_&&requested_start_&&previous.traj_id_>0&&
                route_failure!="HANDOVER_PREFIX_COLLISION"&&!manager.grid_map_->getOdomDepthTimeout()) {
            const double left=(previous.start_time_+rclcpp::Duration::from_seconds(previous.duration_)-*requested_start_).seconds();
            const double speed=previous.velocity_traj_.evaluateDeBoorT(std::clamp((*requested_start_-previous.start_time_).seconds(),0.0,previous.duration_)).norm();
            if(left<speed/std::max(.1,manager.pp_.max_acc_)+1.0&&
               trajectoryPrefixSafe(previous,std::max(0.0,(begin-previous.start_time_).seconds()),(*requested_start_-previous.start_time_).seconds())&&
               manager.brakeTrajectory(previous,*requested_start_)) {
                plan_and_refine_success=true;braking_active_=true;guide_recovery_active_=false;
            }
        }
        const double compute_ros=std::max(0.0,(node_->now()-begin).seconds());
        const double compute_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-wall_begin).count();
        planning_lead_=std::clamp(std::max({handover_delay_,planning_lead_*(route_success?.95:1.0),compute_ros+.08}),handover_delay_,handover_max_delay_);
        if(route_success)failed_plan_speed_scale_=std::min(1.0,failed_plan_speed_scale_+.05);
        else failed_plan_speed_scale_=std::max(.25,failed_plan_speed_scale_*.8);
        std_msgs::msg::String status;
        status.data="success="+std::to_string(plan_and_refine_success)+" mode="+(braking_active_?"BRAKE":guide_recovery_active_?"GUIDE_RECOVERY":"ROUTE")+" reason="+route_failure+
            " compute_ms="+std::to_string(compute_ms)+" lead_s="+std::to_string(planning_lead_)+
            " traj_id="+std::to_string(manager.local_data_.traj_id_)+" guide_speed_scale="+std::to_string(failed_plan_speed_scale_)+
            " start_source="+(start_from_odometry_?"ODOMETRY":"ACTIVE_TRAJECTORY")+
            " guide_profile="+(guide_recovery_active_?(manager.guide_recovery_smooth_?"SMOOTH":"STOP_AT_CORNERS"):"NONE");
        continuity_pub_->publish(status);
        if(!plan_and_refine_success||braking_active_||used_guide_recovery)RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),1000,"Planning continuity: %s",status.data.c_str());
        have_new_target_ = false;

        cout << "refine_success=" << plan_and_refine_success << endl;

        if (plan_and_refine_success)
        {
            emergency_hold_active_=false;
            auto info = &planner_manager_->local_data_;
            handover_pending_=previous.traj_id_>0&&node_->now()<info->start_time_;
            if(handover_pending_)handover_previous_=previous;

            traj_utils::msg::Bspline bspline;
            bspline.order = 3;
            bspline.start_time = info->start_time_;
            bspline.traj_id = info->traj_id_;

            Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
            bspline.pos_pts.reserve(pos_pts.cols());
            for (int i = 0; i < pos_pts.cols(); ++i)
            {
                geometry_msgs::msg::Point pt;
                pt.x = pos_pts(0, i);
                pt.y = pos_pts(1, i);
                pt.z = pos_pts(2, i);
                bspline.pos_pts.push_back(pt);
            }

            Eigen::VectorXd knots = info->position_traj_.getKnot();

            bspline.knots.reserve(knots.rows());
            for (int i = 0; i < knots.rows(); ++i)
            {
                bspline.knots.push_back(knots(i));
            }

            /* 1. publish traj to traj_server */
            bspline_pub_->publish(bspline);

            /* 2. publish traj to the next drone of swarm */

            /* 3. publish traj for visualization */
            visualization_->displayOptimalList(info->position_traj_.get_control_points(), 0);
        }

        return plan_and_refine_success;
    }

    void EGOReplanFSM::publishSwarmTrajs(bool startup_pub)
    {
        auto info = &planner_manager_->local_data_;

        traj_utils::msg::Bspline bspline;
        bspline.order = 3;
        bspline.start_time = info->start_time_;
        bspline.drone_id = planner_manager_->pp_.drone_id;
        bspline.traj_id = info->traj_id_;

        Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
        bspline.pos_pts.reserve(pos_pts.cols());
        for (int i = 0; i < pos_pts.cols(); ++i)
        {
            geometry_msgs::msg::Point pt;
            pt.x = pos_pts(0, i);
            pt.y = pos_pts(1, i);
            pt.z = pos_pts(2, i);
            bspline.pos_pts.push_back(pt);
        }

        Eigen::VectorXd knots = info->position_traj_.getKnot();

        bspline.knots.reserve(knots.rows());
        for (int i = 0; i < knots.rows(); ++i)
        {
            bspline.knots.push_back(knots(i));
        }

        if (startup_pub)
        {
            multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
            if (static_cast<int>(multi_bspline_msgs_buf_.traj.size()) == planner_manager_->pp_.drone_id + 1)
            {
                multi_bspline_msgs_buf_.traj.back() = bspline;
            }
            else if (static_cast<int>(multi_bspline_msgs_buf_.traj.size()) == planner_manager_->pp_.drone_id)
            {
                multi_bspline_msgs_buf_.traj.push_back(bspline);
            }
            else
            {
                RCLCPP_ERROR(node_->get_logger(), "Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d",
                             static_cast<int>(multi_bspline_msgs_buf_.traj.size()), planner_manager_->pp_.drone_id);
                // return plan_and_refine_success;
            }
            swarm_trajs_pub_->publish(multi_bspline_msgs_buf_);
        }

        broadcast_bspline_pub_->publish(bspline);
    }

    bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
    {
        handover_pending_=false;braking_active_=false;guide_recovery_active_=false;requested_start_.reset();
        planner_manager_->EmergencyStop(stop_pos);

        auto info = &planner_manager_->local_data_;

        /* publish traj */
        traj_utils::msg::Bspline bspline;
        bspline.order = 3;
        bspline.start_time = info->start_time_;
        bspline.traj_id = info->traj_id_;

        Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
        bspline.pos_pts.reserve(pos_pts.cols());
        for (int i = 0; i < pos_pts.cols(); ++i)
        {
            geometry_msgs::msg::Point pt;
            pt.x = pos_pts(0, i);
            pt.y = pos_pts(1, i);
            pt.z = pos_pts(2, i);
            bspline.pos_pts.push_back(pt);
        }

        Eigen::VectorXd knots = info->position_traj_.getKnot();
        bspline.knots.reserve(knots.rows());
        for (int i = 0; i < knots.rows(); ++i)
        {
            bspline.knots.push_back(knots(i));
        }

        bspline_pub_->publish(bspline);

        return true;
    }

    void EGOReplanFSM::refreshPlanningParameters()
    {
        const auto params=node_->get_parameters({"fsm/planning_horizon","fsm/detour_execution_horizon","fsm/thresh_replan_time","fsm/replan_lead_time"});
        std::vector<double> values;for(const auto &p:params)values.push_back(p.as_double());
        if(values==runtime_planning_values_)return;
        runtime_planning_values_=values;
        planning_horizen_=values[0];detour_execution_horizon_=values[1];replan_thresh_=values[2];replan_lead_time_=values[3];
        planner_manager_->pp_.planning_horizen_=planning_horizen_;
        // The search must cover the new forward target as well as lateral space.
        lateral_guide_.options.radius=std::max(lateral_guide_.options.radius,planning_horizen_+2.0);
        next_plan_attempt_={};
        if(exec_state_==EXEC_TRAJ&&have_target_)changeFSMExecState(REPLAN_TRAJ,"PARAMETERS");
        RCLCPP_INFO(node_->get_logger(),"Planning updated: horizon=%.1fm detour=%.1fm interval=%.2fs lead=%.1fs; targets remain inside paired map bounds",
            planning_horizen_,detour_execution_horizon_,replan_thresh_,replan_lead_time_);
    }

    bool EGOReplanFSM::getRouteLocalTarget() {
        planner_manager_->setGuideSeed({});lateral_guide_handled_=true;
        if(!route_reference_.matches(end_pt_)) {
            planner_manager_->last_plan_failure_="ROUTE_GOAL_MISMATCH";
            RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),1000,
                "Route target rejected: ROUTE_GOAL_MISMATCH active goal=(%.2f %.2f %.2f)",
                end_pt_.x(),end_pt_.y(),end_pt_.z());
            return false;
        }
        Eigen::Vector3d origin,size;planner_manager_->grid_map_->getRegion(origin,size);
        const Eigen::Vector3d margin(std::min(local_target_map_margin_xy_,.45*size.x()),
            std::min(local_target_map_margin_xy_,.45*size.y()),std::min(local_target_map_margin_z_,.45*size.z()));
        const Eigen::Vector3d low=origin+margin,high=origin+size-margin;
        auto inside=[&](const Eigen::Vector3d &p){return (p.array()>=low.array()).all()&&(p.array()<=high.array()).all();};
        auto free=[&](const Eigen::Vector3d &p){return inside(p)&&planner_manager_->grid_map_->getInflateOccupancy(p)==0;};
        if(!inside(start_pt_)) {
            planner_manager_->last_plan_failure_="MEASURED_START_OUTSIDE_ROLLING_MAP";
            RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),1000,
                "Route target rejected: %s start=(%.2f %.2f %.2f) map=[%.2f..%.2f %.2f..%.2f %.2f..%.2f]",
                planner_manager_->last_plan_failure_.c_str(),start_pt_.x(),start_pt_.y(),start_pt_.z(),
                low.x(),high.x(),low.y(),high.y(),low.z(),high.z());
            return false;
        }
        auto seed=route_reference_.prefix(start_pt_,planning_horizen_,inside);
        if(seed.size()<2||(seed.back()-start_pt_).norm()<.2) {
            planner_manager_->last_plan_failure_="ROUTE_PREFIX_TOO_SHORT_OR_OUTSIDE_MAP";
            RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),1000,
                "Route target rejected: %s samples=%zu progress=%.2fm start=(%.2f %.2f %.2f)",
                planner_manager_->last_plan_failure_.c_str(),seed.size(),route_reference_.progress(),
                start_pt_.x(),start_pt_.y(),start_pt_.z());
            return false;
        }
        // Validate the entire seed, including the measured-state connection.
        bool clear=true;const double step=std::max(.03,planner_manager_->grid_map_->getResolution()*.5);
        for(size_t i=1;i<seed.size()&&clear;++i) {
            const int n=std::max(1,int(std::ceil((seed[i]-seed[i-1]).norm()/step)));
            for(int j=0;j<=n;++j)if(!free(seed[i-1]+(seed[i]-seed[i-1])*(double(j)/n))){clear=false;break;}
        }
        if(!clear||lateral_guide_.hasCommittedPath()) {
            // Check measured-state reconnection; never jump across unknown cells.
            while(seed.size()>1&&!free(seed.back()))seed.pop_back();
            if(seed.size()<2) {
                planner_manager_->last_plan_failure_="ROUTE_PREFIX_OCCUPIED";
                return false;
            }
            const auto detour=lateral_guide_.plan(start_pt_,seed.back(),end_pt_,low,high,free);
            if(detour.state==ego_guidance::LateralGuide::State::BLOCKED) {
                planner_manager_->last_plan_failure_=detour.reason.rfind("SEARCH_PENDING",0)==0
                    ?"ROUTE_DETOUR_SEARCH_PENDING":"ROUTE_DETOUR_BLOCKED";
                RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),1000,
                    "Route target rejected: %s detail=%s start=(%.2f %.2f %.2f) prefix_end=(%.2f %.2f %.2f)",
                    planner_manager_->last_plan_failure_.c_str(),detour.reason.c_str(),
                    start_pt_.x(),start_pt_.y(),start_pt_.z(),seed.back().x(),seed.back().y(),seed.back().z());
                return false;
            }
            if(detour.state==ego_guidance::LateralGuide::State::DETOUR) {
                seed=ego_guidance::LateralGuide::prefix(detour.path,std::min(planning_horizen_,detour_execution_horizon_));
                if(seed.size()<2) {
                    planner_manager_->last_plan_failure_="ROUTE_DETOUR_PREFIX_TOO_SHORT";
                    return false;
                }
            } else if(detour.state!=ego_guidance::LateralGuide::State::DIRECT) {
                planner_manager_->last_plan_failure_="ROUTE_DETOUR_STATE_INVALID";
                return false;
            }
        }
        local_target_pt_=seed.back();local_target_vel_.setZero();
        if((local_target_pt_-end_pt_).norm()>.1) {
            const Eigen::Vector3d tangent=seed.back()-seed[seed.size()-2];
            double speed=planner_manager_->pp_.max_vel_*.8;
            for(size_t i=1;i+1<seed.size();++i) {
                const Eigen::Vector3d a=seed[i]-seed[i-1],b=seed[i+1]-seed[i];
                if(a.norm()<.001||b.norm()<.001)continue;
                const double bend=1-std::sqrt((1+std::clamp(a.normalized().dot(b.normalized()),-1.,1.))*.5);
                if(bend>.01)speed=std::min(speed,std::sqrt(std::max(.1,planner_manager_->pp_.max_acc_)*.8/bend));
            }
            if(tangent.norm()>.001)local_target_vel_=tangent.normalized()*speed*failed_plan_speed_scale_;
        }
        // Continue the checked executing spline. Rebuilding a complete
        // polyline seed at every tick makes small occupancy changes steer
        // successive optimizations to alternating sides of the same passage.
        planner_manager_->setGuideSeed(seed,true);
        nav_msgs::msg::Path message;message.header.frame_id="ego_map";message.header.stamp=node_->now();
        for(const auto &p:seed){geometry_msgs::msg::PoseStamped q;q.header=message.header;q.pose.orientation.w=1;
            q.pose.position.x=p.x();q.pose.position.y=p.y();q.pose.position.z=p.z();message.poses.push_back(q);}
        guide_pub_->publish(message);
        return true;
    }

    bool EGOReplanFSM::getLocalTarget()
    {
        // Reset per-attempt reason before any route, map or guide rejection.
        // Otherwise a previous failure survives and masks the actual blocker.
        planner_manager_->last_plan_failure_="GUIDE_OR_LOCAL_TARGET_UNAVAILABLE";
        refreshPlanningParameters();
        if(use_global_route_)return getRouteLocalTarget();
        planner_manager_->setGuideSeed({});
        lateral_guide_handled_ = false;
        // EGO upstream selects a local target only by Euclidean planning_horizon.
        // With a finite rolling 3-D map that is unsafe: e.g. a 25 m planning
        // horizon and a 30 m-high map can place a mostly-vertical local target
        // outside the +/-15 m Z window. getInflateOccupancy() returns -1 outside
        // the map and the optimizer interprets that as occupied, producing
        // "terminal point ... is in obstacle" forever after a waypoint switch.
        //
        // Select the furthest FREE target along the global trajectory that is
        // simultaneously:
        //   1) no farther than planning_horizon from the current state; and
        //   2) inside the CURRENT rolling-map bounds with an explicit margin.
        // The global mission goal itself is NOT changed. As the vehicle moves and
        // the rolling window follows it, the local target advances toward the same
        // original end_pt_.

        const double max_vel = std::max(0.1, planner_manager_->pp_.max_vel_);
        const double t_step = std::max(0.01, planning_horizen_ / 20.0 / max_vel);
        const double duration = planner_manager_->global_data_.global_duration_;

        Eigen::Vector3d map_origin, map_size;
        planner_manager_->grid_map_->getRegion(map_origin, map_size);

        // Never allow the configured margin to consume the map itself.
        const double margin_xy = std::min(
            local_target_map_margin_xy_,
            0.45 * std::min(map_size.x(), map_size.y()));
        const double margin_z = std::min(
            local_target_map_margin_z_,
            0.45 * map_size.z());

        const Eigen::Vector3d safe_min =
            map_origin + Eigen::Vector3d(margin_xy, margin_xy, margin_z);
        const Eigen::Vector3d safe_max =
            map_origin + map_size - Eigen::Vector3d(margin_xy, margin_xy, margin_z);

        auto inside_safe_map = [&](const Eigen::Vector3d& p) -> bool
        {
            return p.x() >= safe_min.x() && p.x() <= safe_max.x() &&
                   p.y() >= safe_min.y() && p.y() <= safe_max.y() &&
                   p.z() >= safe_min.z() && p.z() <= safe_max.z();
        };

        // First re-anchor progress to the point on the remaining global trajectory
        // that is closest to the current replanning start state. This preserves the
        // original EGO progress semantics and prevents selecting a point behind UAV.
        double nearest_t = planner_manager_->global_data_.last_progress_time_;
        double nearest_dist = std::numeric_limits<double>::infinity();
        // Clamp the final increment onto duration: stepping past it used to
        // omit the exact mission endpoint on almost every non-integral leg.
        for (double t = std::clamp(planner_manager_->global_data_.last_progress_time_,0.0,duration);
             ; t = std::min(duration,t+t_step))
        {
            const double tc = std::min(t, duration);
            const Eigen::Vector3d p = planner_manager_->global_data_.getPosition(tc);
            const double d = (p - start_pt_).norm();
            if (d < nearest_dist)
            {
                nearest_dist = d;
                nearest_t = tc;
            }
            if (tc >= duration)
                break;
        }
        planner_manager_->global_data_.last_progress_time_ = nearest_t;

        bool found = false;
        bool selected_global_end = false;
        double selected_t = nearest_t;
        Eigen::Vector3d selected_pt = start_pt_;
        double selected_dist = 0.0;

        for (double t = nearest_t; ; t = std::min(duration,t+t_step))
        {
            const double tc = std::min(t, duration);
            Eigen::Vector3d p = planner_manager_->global_data_.getPosition(tc);
            double d = (p - start_pt_).norm();
            const bool horizon_clipped=d>planning_horizen_;
            if(horizon_clipped) {p=start_pt_+(p-start_pt_)*(planning_horizen_/d);d=planning_horizen_;}

            // Once the global trajectory leaves the safe rolling-map box there is
            // no benefit in looking farther ahead; all later terminal candidates
            // along this local segment would be outside currently known space.
            if (!inside_safe_map(p))
            {
                if (found)
                    break;
                if (tc >= duration)
                    break;
                continue;
            }

            const int occ_state = planner_manager_->grid_map_->getInflateOccupancy(p);
            bool clear=occ_state==0;
            if(clear&&lateral_guide_enabled_) {
                const double padding=lateral_guide_.options.clearance;
                for(int dx=-1;dx<=1&&clear;++dx)for(int dy=-1;dy<=1&&clear;++dy) {
                    const Eigen::Vector3d q=p+Eigen::Vector3d(dx*padding,dy*padding,0);
                    clear=inside_safe_map(q)&&planner_manager_->grid_map_->getInflateOccupancy(q)==0;
                }
            }
            if (clear && d > 0.20)
            {
                found = true;
                selected_t = tc;
                selected_pt = p;
                selected_dist = d;
                selected_global_end = !horizon_clipped&&(tc >= duration - 1e-6);
            }

            if (d >= planning_horizen_ || tc >= duration)
                break;
        }

        if (!found)
        {
            // Do not fabricate a target outside the map and do not reinterpret
            // unknown/out-of-map as a physical obstacle. Keep the target at the
            // current start so the FSM retries after the next map/cloud update.
            local_target_pt_ = start_pt_;
            local_target_vel_.setZero();
            RCLCPP_ERROR_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 1000,
                "No safe local target inside rolling GridMap. start=(%.2f %.2f %.2f) "
                "map=[%.2f..%.2f %.2f..%.2f %.2f..%.2f] goal=(%.2f %.2f %.2f)",
                start_pt_.x(), start_pt_.y(), start_pt_.z(),
                safe_min.x(), safe_max.x(), safe_min.y(), safe_max.y(),
                safe_min.z(), safe_max.z(),
                end_pt_.x(), end_pt_.y(), end_pt_.z());
            return false;
        }

        local_target_pt_ = selected_pt;

        // Stop only when the selected local target is the actual global end point.
        // A map-limited intermediate target must retain trajectory velocity so the
        // vehicle continues through successive rolling windows instead of braking at
        // every map boundary.
        if (selected_global_end ||
            (end_pt_ - local_target_pt_).norm() <
                (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) /
                (2.0 * std::max(0.1, planner_manager_->pp_.max_acc_)))
        {
            local_target_vel_ = selected_global_end
                ? Eigen::Vector3d::Zero()
                : planner_manager_->global_data_.getVelocity(selected_t);
        }
        else
        {
            local_target_vel_ = planner_manager_->global_data_.getVelocity(selected_t);
        }
        local_target_vel_*=failed_plan_speed_scale_;

        if (lateral_guide_enabled_) {
            lateral_guide_.options.collision_step = std::max(0.05, planner_manager_->grid_map_->getResolution()*0.5);
            const auto result = lateral_guide_.plan(start_pt_,local_target_pt_,end_pt_,safe_min,safe_max,
                [&](const Eigen::Vector3d &p) { return planner_manager_->grid_map_->getInflateOccupancy(p)==0; });
            nav_msgs::msg::Path message;
            message.header.stamp=node_->now(); message.header.frame_id="ego_map";
            for (const auto &p:result.path) {
                geometry_msgs::msg::PoseStamped pose;
                pose.header=message.header; pose.pose.position.x=p.x(); pose.pose.position.y=p.y(); pose.pose.position.z=p.z();
                pose.pose.orientation.w=1.0; message.poses.push_back(pose);
            }
            guide_pub_->publish(message);
            if(result.state==ego_guidance::LateralGuide::State::DIRECT&&result.reason=="CONFIRMED_LINE_OF_SIGHT")
                RCLCPP_INFO(node_->get_logger(),"Detour guide: CONFIRMED_LINE_OF_SIGHT, shorter checked route; original mission goal preserved");
            if (result.state==ego_guidance::LateralGuide::State::BLOCKED) {
                lateral_guide_handled_=true;
                if(result.reason.rfind("SEARCH_PENDING",0)==0) {
                    RCLCPP_INFO_THROTTLE(node_->get_logger(),*node_->get_clock(),1000,
                        "Detour search: %s; frontier retained, waiting for a checked complete path",result.reason.c_str());
                } else {
                    RCLCPP_WARN_THROTTLE(node_->get_logger(),*node_->get_clock(),1000,
                        "Lateral guide blocked: %s. Keep collision checks; no random side switching.",result.reason.c_str());
                }
                return false;
            }
            if (result.state==ego_guidance::LateralGuide::State::DETOUR) {
                const auto seed=ego_guidance::LateralGuide::prefix(result.path,
                    std::min(planning_horizen_,detour_execution_horizon_));
                if (seed.size()<2) return false;
                local_target_pt_=seed.back();
                const Eigen::Vector3d tangent=seed.back()-seed[seed.size()-2];
                local_target_vel_.setZero();
                if ((local_target_pt_-end_pt_).norm()>=0.1 && tangent.norm()>1e-6)
                {
                    const double length=ego_guidance::LateralGuide::length(seed);
                    double speed=std::min(max_vel*.8,std::sqrt(std::max(.1,planner_manager_->pp_.max_acc_)*length));
                    for(size_t i=1;i+1<seed.size();++i) {
                        const auto a=seed[i]-seed[i-1],b=seed[i+1]-seed[i];
                        if(a.norm()<.01||b.norm()<.01)continue;
                        const double cosine=std::clamp(a.normalized().dot(b.normalized()),-1.0,1.0);
                        const double bend=1-std::sqrt((1+cosine)*.5);
                        if(bend>.01)speed=std::min(speed,std::sqrt(std::max(.1,planner_manager_->pp_.max_acc_)*2.0/bend));
                    }
                    local_target_vel_=tangent.normalized()*speed*failed_plan_speed_scale_;
                }
                planner_manager_->setGuideSeed(seed,result.reused&&!emergency_hold_active_);
                lateral_guide_handled_=true;
                RCLCPP_INFO_THROTTLE(node_->get_logger(),*node_->get_clock(),1000,
                    "Detour guide: %s %s, full_length=%.1fm seed_length=%.1fm, original mission goal preserved",
                    result.reused?"REUSED":"NEW",result.reason.c_str(),ego_guidance::LateralGuide::length(result.path),
                    ego_guidance::LateralGuide::length(seed));
            }
        }

        // Diagnostic that immediately distinguishes an occupied target from an
        // out-of-map target. This should appear when a long/vertical leg is clipped
        // by the rolling window; that is now normal and no longer a planning error.
        if (selected_dist + 0.20 < planning_horizen_ && !selected_global_end)
        {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), 1000,
                "Local target shortened by rolling-map bounds: %.2f m < horizon %.2f m; "
                "target=(%.2f %.2f %.2f), map_safe=[%.2f..%.2f %.2f..%.2f %.2f..%.2f]",
                selected_dist, planning_horizen_,
                local_target_pt_.x(), local_target_pt_.y(), local_target_pt_.z(),
                safe_min.x(), safe_max.x(), safe_min.y(), safe_max.y(),
                safe_min.z(), safe_max.z());
        }
        return true;
    }
} // namespace ego_planner
