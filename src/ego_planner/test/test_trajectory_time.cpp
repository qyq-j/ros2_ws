// Exercise trajectory math directly: no ROS nodes, publishers, or flight commands.
#define EGO_TRAJ_SERVER_NO_MAIN
#include "../src/traj_server.cpp"

#include <gtest/gtest.h>
#include <rcl/time.h>
#include <cmath>

namespace
{
void loadLinearTrajectory()
{
    pending_trajectory_.reset();latest_trajectory_id_=-1;receive_traj_=false;
    Eigen::MatrixXd points = Eigen::MatrixXd::Zero(3, 6);
    for (int i = 0; i < points.cols(); ++i)
        points(0, i) = i;
    UniformBspline spline(points, 3, 1.0);
    const auto knots = spline.getKnot();

    auto message = std::make_shared<traj_utils::msg::Bspline>();
    message->order = 3;
    message->traj_id = 7;
    message->start_time = rclcpp::Time(42, 0, RCL_ROS_TIME);
    for (int i = 0; i < knots.size(); ++i)
        message->knots.push_back(knots(i));
    for (int i = 0; i < points.cols(); ++i)
    {
        geometry_msgs::msg::Point point;
        point.x = points(0, i);
        message->pos_pts.push_back(point);
    }
    bsplineCallback(message);
    last_yaw_ = 0.0;
    last_yaw_dot_ = 0.0;
}
}

TEST(TrajectoryTime, FutureHandoverKeepsOldCommandAndMatchesPositionVelocityAcceleration)
{
    loadLinearTrajectory();
    const auto switch_time=rclcpp::Time(42,500000000,RCL_ROS_TIME);
    const auto old=traj_;
    const auto position=old[0].evaluateDeBoorT(.5),velocity=old[1].evaluateDeBoorT(.5),acceleration=old[2].evaluateDeBoorT(.5);
    Eigen::MatrixXd points(3,9);
    for(int i=0;i<9;++i)points.col(i)=position+(i-1)*.2*velocity;
    UniformBspline spline(points,3,.2);
    traj_utils::msg::Bspline next;next.order=3;next.traj_id=8;next.start_time=switch_time;
    for(int i=0;i<9;++i) {geometry_msgs::msg::Point p;p.x=points(0,i);p.y=points(1,i);p.z=points(2,i);next.pos_pts.push_back(p);}
    for(const double knot:spline.getKnot())next.knots.push_back(knot);
    ASSERT_TRUE(scheduleTrajectory(next,rclcpp::Time(42,100000000,RCL_ROS_TIME)));
    ASSERT_TRUE(pending_trajectory_);EXPECT_EQ(traj_id_,7);
    // Command availability must persist throughout the waiting interval.
    for(int i=10;i<50;++i) {
        promoteTrajectory(rclcpp::Time(42,i*10000000,RCL_ROS_TIME));
        EXPECT_TRUE(receive_traj_);EXPECT_EQ(traj_id_,7);
    }
    promoteTrajectory(switch_time);
    EXPECT_FALSE(pending_trajectory_);EXPECT_EQ(traj_id_,8);
    EXPECT_LT((traj_[0].evaluateDeBoorT(0)-position).norm(),1e-9);
    EXPECT_LT((traj_[1].evaluateDeBoorT(0)-velocity).norm(),1e-9);
    EXPECT_LT((traj_[2].evaluateDeBoorT(0)-acceleration).norm(),1e-9);
    EXPECT_FALSE(scheduleTrajectory(next,switch_time)); // Duplicate cannot reset progress.
    auto invalid=next;invalid.traj_id=9;invalid.pos_pts[0].x=NAN;
    EXPECT_FALSE(scheduleTrajectory(invalid,switch_time));EXPECT_EQ(traj_id_,8);
    invalid=next;invalid.traj_id=9;invalid.knots[4]=invalid.knots[3];
    EXPECT_FALSE(scheduleTrajectory(invalid,switch_time));EXPECT_EQ(traj_id_,8);
    auto obsolete=next;obsolete.traj_id=10;
    EXPECT_FALSE(scheduleTrajectory(obsolete,rclcpp::Time(43,0,RCL_ROS_TIME)));
}

TEST(TrajectoryTime, EmergencyHoldCancelsFutureMotion)
{
    loadLinearTrajectory();
    traj_utils::msg::Bspline motion;motion.order=3;motion.traj_id=8;
    motion.start_time=rclcpp::Time(43,0,RCL_ROS_TIME);
    for(int i=0;i<6;++i) {geometry_msgs::msg::Point p;p.x=i;motion.pos_pts.push_back(p);}
    for(double knot:traj_[0].getKnot())motion.knots.push_back(knot);
    ASSERT_TRUE(scheduleTrajectory(motion,rclcpp::Time(42,100000000,RCL_ROS_TIME)));
    auto stop=motion;stop.traj_id=9;stop.start_time=rclcpp::Time(42,200000000,RCL_ROS_TIME);
    for(auto &p:stop.pos_pts)p.x=1.2;
    ASSERT_TRUE(scheduleTrajectory(stop,rclcpp::Time(42,200000000,RCL_ROS_TIME)));
    EXPECT_FALSE(pending_trajectory_);EXPECT_EQ(traj_id_,9);
    promoteTrajectory(rclcpp::Time(44,0,RCL_ROS_TIME));
    EXPECT_EQ(traj_id_,9);EXPECT_NEAR(traj_[0].evaluateDeBoorT(.5).x(),1.2,1e-9);
    EXPECT_FALSE(scheduleTrajectory(motion,rclcpp::Time(42,300000000,RCL_ROS_TIME)));
}

TEST(TrajectoryTime, AlreadyExpiredReplacementIsRejectedEvenInsideTransportGrace)
{
    loadLinearTrajectory();
    auto short_path=traj_utils::msg::Bspline();
    short_path.order=3;short_path.traj_id=8;
    short_path.start_time=rclcpp::Time(42,0,RCL_ROS_TIME);
    Eigen::MatrixXd points=Eigen::MatrixXd::Zero(3,6);
    UniformBspline spline(points,3,.05); // 150 ms duration, 200 ms old.
    for(int i=0;i<6;++i)short_path.pos_pts.emplace_back();
    for(double knot:spline.getKnot())short_path.knots.push_back(knot);
    EXPECT_FALSE(scheduleTrajectory(short_path,rclcpp::Time(42,200000000,RCL_ROS_TIME)));
    EXPECT_EQ(traj_id_,7);
}

TEST(TrajectoryTime, ExhaustionPublishesCompletedInsteadOfFreshReadyEndpoint)
{
    int argc=0;char **argv=nullptr;
    if(!rclcpp::ok())rclcpp::init(argc,argv);
    g_traj_server_node=std::make_shared<rclcpp::Node>("traj_exhaustion_regression");
    auto clock=g_traj_server_node->get_clock();
    ASSERT_EQ(RCL_RET_OK,rcl_enable_ros_time_override(clock->get_clock_handle()));
    ASSERT_EQ(RCL_RET_OK,rcl_set_ros_time_override(clock->get_clock_handle(),42000000000LL));
    pos_cmd_pub=g_traj_server_node->create_publisher<quadrotor_msgs::msg::PositionCommand>("/offline_position_cmd",1);
    loadLinearTrajectory();
    ASSERT_EQ(RCL_RET_OK,rcl_set_ros_time_override(clock->get_clock_handle(),44990000000LL));
    cmdCallback();
    EXPECT_EQ(cmd.trajectory_flag,quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY);
    ASSERT_EQ(RCL_RET_OK,rcl_set_ros_time_override(clock->get_clock_handle(),45000000000LL));
    cmdCallback();
    EXPECT_EQ(cmd.trajectory_flag,quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_COMPLETED);
    EXPECT_EQ(cmd.trajectory_id,7U);
    EXPECT_DOUBLE_EQ(cmd.velocity.x,0);
    pos_cmd_pub.reset();g_traj_server_node.reset();
}

TEST(TrajectoryTime, SimulatedTimestampAndSamplingShareRosClock)
{
    loadLinearTrajectory();
    rclcpp::Clock clock(RCL_ROS_TIME);
    ASSERT_EQ(RCL_RET_OK, rcl_enable_ros_time_override(clock.get_clock_handle()));
    ASSERT_EQ(RCL_RET_OK, rcl_set_ros_time_override(clock.get_clock_handle(), 42500000000LL));
    ASSERT_EQ(start_time_.get_clock_type(), clock.get_clock_type());
    const double elapsed = (clock.now() - start_time_).seconds();
    EXPECT_DOUBLE_EQ(elapsed, 0.5);
    EXPECT_NEAR(traj_[0].evaluateDeBoorT(elapsed).x(), 1.5, 1e-9);
}

TEST(TrajectoryTime, PausedClockKeepsFiniteYaw)
{
    loadLinearTrajectory();
    last_yaw_ = 0.7;
    last_yaw_dot_ = 0.4;
    Eigen::Vector3d position = traj_[0].evaluateDeBoorT(0.5);
    auto now = rclcpp::Time(42, 500000000, RCL_ROS_TIME);
    auto previous = now;
    const auto yaw = calculate_yaw(0.5, position, now, previous);
    EXPECT_DOUBLE_EQ(yaw.first, 0.7);
    EXPECT_DOUBLE_EQ(yaw.second, 0.0);
    EXPECT_TRUE(std::isfinite(yaw.first));
    EXPECT_TRUE(std::isfinite(yaw.second));

    // The aligned case previously divided zero yaw error by zero elapsed time.
    last_yaw_ = 0.0;
    const auto aligned = calculate_yaw(0.5, position, now, previous);
    EXPECT_DOUBLE_EQ(aligned.first, 0.0);
    EXPECT_DOUBLE_EQ(aligned.second, 0.0);
}

TEST(TrajectoryTime, ClockRewindKeepsYawThenNormalUpdatesResume)
{
    loadLinearTrajectory();
    time_forward_ = 1.0;
    last_yaw_ = 0.7;
    Eigen::Vector3d position = traj_[0].evaluateDeBoorT(0.5);
    auto now = rclcpp::Time(42, 500000000, RCL_ROS_TIME);
    auto previous = rclcpp::Time(43, 0, RCL_ROS_TIME);
    auto yaw = calculate_yaw(0.5, position, now, previous);
    EXPECT_DOUBLE_EQ(yaw.first, 0.7);
    EXPECT_DOUBLE_EQ(yaw.second, 0.0);

    previous = now;
    now = now + rclcpp::Duration::from_seconds(0.1);
    yaw = calculate_yaw(0.6, position, now, previous);
    EXPECT_LT(yaw.first, 0.7);
    EXPECT_LE(std::abs(yaw.first - 0.7), M_PI * 0.1);
    EXPECT_TRUE(std::isfinite(yaw.second));
}

TEST(TrajectoryTime, VerticalClimbWithSmallHorizontalNoiseKeepsHeading)
{
    Eigen::MatrixXd points=Eigen::MatrixXd::Zero(3,6);
    for(int i=0;i<6;++i) {points(0,i)=i*.001;points(1,i)=-i*.001;points(2,i)=i;}
    UniformBspline spline(points,3,1.0);
    traj_={spline,spline.getDerivative(),spline.getDerivative().getDerivative()};
    traj_duration_=spline.getTimeSum();time_forward_=1.0;
    last_yaw_=1.1;last_yaw_dot_=0;
    Eigen::Vector3d position=traj_[0].evaluateDeBoorT(.5);
    auto previous=rclcpp::Time(42,0,RCL_ROS_TIME);
    auto now=previous+rclcpp::Duration::from_seconds(.1);
    const auto yaw=calculate_yaw(.5,position,now,previous);
    EXPECT_NEAR(yaw.first,1.1,1e-12);
    EXPECT_NEAR(yaw.second,0,1e-12);
}
