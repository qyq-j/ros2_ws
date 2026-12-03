#include "bspline_opt/uniform_bspline.h"
#include "nav_msgs/msg/odometry.hpp"
#include "traj_utils/msg/bspline.hpp"
#include "quadrotor_msgs/msg/position_command.hpp"
#include <rclcpp/rclcpp.hpp>
#include <optional>
#include <algorithm>

static rclcpp::Node::SharedPtr g_traj_server_node;

rclcpp::Publisher<quadrotor_msgs::msg::PositionCommand>::SharedPtr pos_cmd_pub;

quadrotor_msgs::msg::PositionCommand cmd;
double pos_gain[3] = {0, 0, 0};
double vel_gain[3] = {0, 0, 0};

using ego_planner::UniformBspline;

bool receive_traj_ = false;
vector<UniformBspline> traj_;
double traj_duration_;
rclcpp::Time start_time_;
int traj_id_;

// yaw control
double last_yaw_, last_yaw_dot_;
double time_forward_;

struct ScheduledTrajectory
{
    vector<UniformBspline> trajectory;
    double duration;
    rclcpp::Time start;
    int id;
};
std::optional<ScheduledTrajectory> pending_trajectory_;
int latest_trajectory_id_=-1;

void activateTrajectory(ScheduledTrajectory trajectory)
{
    traj_=std::move(trajectory.trajectory);
    traj_duration_=trajectory.duration;start_time_=trajectory.start;traj_id_=trajectory.id;
    receive_traj_=true;
}

void promoteTrajectory(const rclcpp::Time &now)
{
    if(pending_trajectory_&&now>=pending_trajectory_->start) {
        activateTrajectory(std::move(*pending_trajectory_));pending_trajectory_.reset();
    }
}

bool scheduleTrajectory(const traj_utils::msg::Bspline &msg,const rclcpp::Time &now)
{
    if(msg.order!=3||msg.pos_pts.size()<6||msg.knots.size()!=msg.pos_pts.size()+4||
       msg.traj_id<=latest_trajectory_id_)return false;
    Eigen::MatrixXd points(3,msg.pos_pts.size());
    Eigen::VectorXd knots(msg.knots.size());
    for(size_t i=0;i<msg.knots.size();++i) {
        if(!std::isfinite(msg.knots[i])||(i&&msg.knots[i]<=msg.knots[i-1]))return false;
        knots(i)=msg.knots[i];
    }
    for(size_t i=0;i<msg.pos_pts.size();++i) {
        const auto &p=msg.pos_pts[i];points.col(i)=Eigen::Vector3d(p.x,p.y,p.z);
    }
    if(!points.allFinite())return false;
    UniformBspline spline(points,3,.1);spline.setKnot(knots);
    const double duration=spline.getTimeSum();
    if(!std::isfinite(duration)||duration<=0)return false;
    const auto start=rclcpp::Time(msg.start_time,RCL_ROS_TIME);
    const double age=(now-start).seconds();
    if(age>.25||age>=duration)return false; // A short expired spline is obsolete too.
    ScheduledTrajectory incoming{{spline,spline.getDerivative(),spline.getDerivative().getDerivative()},duration,start,msg.traj_id};
    promoteTrajectory(now);
    latest_trajectory_id_=msg.traj_id;
    if(start>now)pending_trajectory_=std::move(incoming);
    else {
        pending_trajectory_.reset(); // An immediate emergency hold cancels scheduled motion.
        activateTrajectory(std::move(incoming));
    }
    return true;
}

void bsplineCallback(traj_utils::msg::Bspline::ConstPtr msg)
{
    if(!msg)return;
    const auto now=g_traj_server_node?g_traj_server_node->now():rclcpp::Time(msg->start_time,RCL_ROS_TIME);
    if(!scheduleTrajectory(*msg,now)&&g_traj_server_node)
        RCLCPP_WARN_THROTTLE(g_traj_server_node->get_logger(),*g_traj_server_node->get_clock(),1000,
            "Reject stale, out-of-order or invalid B-spline id=%ld",static_cast<long>(msg->traj_id));
}

std::pair<double, double> calculate_yaw(double t_cur, Eigen::Vector3d& pos, rclcpp::Time& time_now,
                                        rclcpp::Time& time_last)
{
    constexpr double PI = 3.1415926;
    constexpr double YAW_DOT_MAX_PER_SEC = PI;
    const double dt = (time_now - time_last).seconds();
    // Wall timers still run while /clock is paused or has just moved backwards.
    if (dt <= 0.0)
    {
        last_yaw_dot_ = 0.0;
        return {last_yaw_, 0.0};
    }
    // constexpr double YAW_DOT_DOT_MAX_PER_SEC = PI;
    std::pair<double, double> yaw_yawdot(0, 0);
    double yaw = 0;
    double yawdot = 0;

    Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_
                              ? traj_[0].evaluateDeBoorT(t_cur + time_forward_) - pos
                              : traj_[0].evaluateDeBoorT(traj_duration_) - pos;
    // Vertical motion must not turn tiny XY fitting noise into heading changes.
    double yaw_temp = dir.head<2>().norm() > 0.2 ? atan2(dir(1), dir(0)) : last_yaw_;
    double max_yaw_change = YAW_DOT_MAX_PER_SEC * dt;
    if (yaw_temp - last_yaw_ > PI)
    {
        if (yaw_temp - last_yaw_ - 2 * PI < -max_yaw_change)
        {
            yaw = last_yaw_ - max_yaw_change;
            if (yaw < -PI)
                yaw += 2 * PI;

            yawdot = -YAW_DOT_MAX_PER_SEC;
        }
        else
        {
            yaw = yaw_temp;
            if (yaw - last_yaw_ > PI)
                yawdot = -YAW_DOT_MAX_PER_SEC;
            else
                yawdot = (yaw_temp - last_yaw_) / dt;
        }
    }
    else if (yaw_temp - last_yaw_ < -PI)
    {
        if (yaw_temp - last_yaw_ + 2 * PI > max_yaw_change)
        {
            yaw = last_yaw_ + max_yaw_change;
            if (yaw > PI)
                yaw -= 2 * PI;

            yawdot = YAW_DOT_MAX_PER_SEC;
        }
        else
        {
            yaw = yaw_temp;
            if (yaw - last_yaw_ < -PI)
                yawdot = YAW_DOT_MAX_PER_SEC;
            else
                yawdot = (yaw_temp - last_yaw_) / dt;
        }
    }
    else
    {
        if (yaw_temp - last_yaw_ < -max_yaw_change)
        {
            yaw = last_yaw_ - max_yaw_change;
            if (yaw < -PI)
                yaw += 2 * PI;

            yawdot = -YAW_DOT_MAX_PER_SEC;
        }
        else if (yaw_temp - last_yaw_ > max_yaw_change)
        {
            yaw = last_yaw_ + max_yaw_change;
            if (yaw > PI)
                yaw -= 2 * PI;

            yawdot = YAW_DOT_MAX_PER_SEC;
        }
        else
        {
            yaw = yaw_temp;
            if (yaw - last_yaw_ > PI)
                yawdot = -YAW_DOT_MAX_PER_SEC;
            else if (yaw - last_yaw_ < -PI)
                yawdot = YAW_DOT_MAX_PER_SEC;
            else
                yawdot = (yaw_temp - last_yaw_) / dt;
        }
    }

    if (fabs(yaw - last_yaw_) <= max_yaw_change)
        yaw = 0.5 * last_yaw_ + 0.5 * yaw; // nieve LPF
    yawdot = 0.5 * last_yaw_dot_ + 0.5 * yawdot;
    last_yaw_ = yaw;
    last_yaw_dot_ = yawdot;

    yaw_yawdot.first = yaw;
    yaw_yawdot.second = yawdot;

    return yaw_yawdot;
}

void cmdCallback()
{
    const auto current_time=g_traj_server_node->now();
    promoteTrajectory(current_time);
    /* Keep publishing the active trajectory until a scheduled handover. */
    if (!receive_traj_)
        return;

    rclcpp::Time time_now = g_traj_server_node->now();
    double t_cur = (time_now - start_time_).seconds();

    Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero()), pos_f;
    std::pair<double, double> yaw_yawdot(0, 0);

    static rclcpp::Time time_last = g_traj_server_node->now();
    if (t_cur < traj_duration_ && t_cur >= 0.0)
    {
        pos = traj_[0].evaluateDeBoorT(t_cur);
        vel = traj_[1].evaluateDeBoorT(t_cur);
        acc = traj_[2].evaluateDeBoorT(t_cur);

        /*** calculate yaw ***/
        yaw_yawdot = calculate_yaw(t_cur, pos, time_now, time_last);
        /*** calculate yaw ***/

        double tf = min(traj_duration_, t_cur + 2.0);
        pos_f = traj_[0].evaluateDeBoorT(tf);
    }
    else if (t_cur >= traj_duration_)
    {
        /* hover when finish traj_ */
        pos = traj_[0].evaluateDeBoorT(traj_duration_);
        vel.setZero();
        acc.setZero();

        yaw_yawdot.first = last_yaw_;
        yaw_yawdot.second = 0;

        pos_f = pos;
    }
    else
    {
        // A future trajectory or a simulation reset must not publish a zero-position command.
        time_last = time_now;
        return;
    }
    time_last = time_now;

    cmd.header.stamp = time_now;
    cmd.header.frame_id = "ego_map";
    // The heartbeat timestamp describes publication, not remaining trajectory
    // validity. Do not disguise an exhausted endpoint as a fresh moving plan.
    cmd.trajectory_flag = t_cur >= traj_duration_
        ? quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_COMPLETED
        : quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY;
    cmd.trajectory_id = traj_id_;

    cmd.position.x = pos(0);
    cmd.position.y = pos(1);
    cmd.position.z = pos(2);

    cmd.velocity.x = vel(0);
    cmd.velocity.y = vel(1);
    cmd.velocity.z = vel(2);

    cmd.acceleration.x = acc(0);
    cmd.acceleration.y = acc(1);
    cmd.acceleration.z = acc(2);

    cmd.yaw = yaw_yawdot.first;
    cmd.yaw_dot = yaw_yawdot.second;

    last_yaw_ = cmd.yaw;

    pos_cmd_pub->publish(cmd);
}

#ifndef EGO_TRAJ_SERVER_NO_MAIN
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("traj_server");
    g_traj_server_node = node;

    auto bspline_sub = node->create_subscription<traj_utils::msg::Bspline>(
        "planning/bspline",
        10,
        bsplineCallback);

    pos_cmd_pub = node->create_publisher<quadrotor_msgs::msg::PositionCommand>(
        "/position_cmd",
        50);

    auto cmd_timer = node->create_wall_timer(
        std::chrono::milliseconds(10),
        cmdCallback);

    /* control parameter */
    cmd.kx[0] = pos_gain[0];
    cmd.kx[1] = pos_gain[1];
    cmd.kx[2] = pos_gain[2];

    cmd.kv[0] = vel_gain[0];
    cmd.kv[1] = vel_gain[1];
    cmd.kv[2] = vel_gain[2];

    node->declare_parameter("traj_server/time_forward", -1.0);
    node->get_parameter("traj_server/time_forward", time_forward_);

    last_yaw_ = 0.0;
    last_yaw_dot_ = 0.0;

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_WARN(node->get_logger(), "[Traj server]: ready.");

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
#endif
