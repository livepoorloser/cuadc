#include "rtk_convert/rtk_convert.h"
#include <tf/transform_datatypes.h>

namespace RTK
{

void RTK::InitPublisher()
{
    if(config_.rtk.PX4_V13)
    {
        rtk_pose_pub_v13_ = nh_.advertise<geometry_msgs::PoseStamped>("mavros/vision_pose/pose", 1);
    }
    else if(config_.rtk.PX4_V14)
    {
        rtk_odom_pub_v14_ = nh_.advertise<nav_msgs::Odometry>("mavros/odometry/out", 1);
        rtk_status_pub_ = nh_.advertise<mavros_msgs::CompanionProcessStatus>("mavros/companion_process/status", 1);
    }
    home_state_pub_ = nh_.advertise<std_msgs::Bool>("cuadc/home_state", 1);
    home_position_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("cuadc/home_position", 1);
    ecec_Timer_ = nh_.createTimer(ros::Duration(ros::Rate(config_.rtk.Rate)), &RTK::execCallback, this);
}

void RTK::InitSubscriber()
{
    rtk_sub_ = nh_.subscribe<nav_msgs::Odometry>(config_.rtk.Subscribe_RTK_topic, 1, &RTK::RTKCallback, this, ros::TransportHints().tcpNoDelay());
    pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>(config_.rtk.Subscribe_Pose_topic, 1, &RTK::PoseCallback, this, ros::TransportHints().tcpNoDelay());
    rtk_navSatFix_sub_ = nh_.subscribe<sensor_msgs::NavSatFix>("navSatFix", 1, &RTK::NavSatFixCallback, this, ros::TransportHints().tcpNoDelay());
    imu_sub_ = nh_.subscribe<sensor_msgs::Imu>("mavros/imu/data", 1, &RTK::ImuCallback, this, ros::TransportHints().tcpNoDelay());
}  

void RTK::NavSatFixCallback(const sensor_msgs::NavSatFixConstPtr &msg)
{
    navSatFix_ = *msg;
    if(!first_rtk_state_)
    {
        last_rtk_state_ = navSatFix_.status.status;
        first_rtk_state_ = true;
        LOG();
    }
    else if(last_rtk_state_ != navSatFix_.status.status)
    {
        last_rtk_state_ = navSatFix_.status.status;
        LOG();
    }
}

void RTK::RTKCallback(const nav_msgs::OdometryConstPtr &msg)
{
    odom_ = *msg;
    pose_.pose = odom_.pose.pose;
    has_odom_ = true;
}

void RTK::PoseCallback(const geometry_msgs::PoseStampedConstPtr &msg)
{
    height_source_ = *msg;
    has_height_source_ = true;
}

void RTK::ImuCallback(const sensor_msgs::ImuConstPtr &msg)
{
    imu_ = *msg;
}

void RTK::LOG()
{
    if(config_.rtk.LOG_ENABLE)
    {
        switch (navSatFix_.status.status)
        {
            case RTK::RTKSTATE::RTK_INIT:
                ROS_INFO("\033[1;30m[RTK] INIT: Waiting for fix...\033[0m");
                break;
            case RTK::RTKSTATE::SPS:
                ROS_INFO("\033[1;37m[RTK] SPS: Meter-level accuracy\033[0m");
                break;
            case RTK::RTKSTATE::DGPS:
                ROS_INFO("\033[1;36m[RTK] DGPS: Decimeter accuracy\033[0m");
                break;
            case RTK::RTKSTATE::INVALID_PPS:
                ROS_WARN("\033[1;31m[RTK] INVALID PPS Status\033[0m");
                break;
            case RTK::RTKSTATE::RTK_FIXED:
                ROS_INFO("\033[1;32m[RTK] Fixed: Centimeter accuracy\033[0m");
                break;
            case RTK::RTKSTATE::RTK_FLOAT:
                ROS_INFO("\033[1;36m[RTK] Float: Decimeter accuracy\033[0m");
                break;
            case RTK::RTKSTATE::RTK_ESTIMATING:
                ROS_INFO("\033[1;31m[RTK] Estimating...\033[0m");
                break;
            default:
                ROS_WARN("\033[1;31m[RTK] Unknown status\033[0m");
                break;
        }
    }
}

void RTK::AttitudeFromRtkImu()
{
    // 1) 提取 RTK yaw
    tf::Quaternion q_rtk;
    tf::quaternionMsgToTF(odom_.pose.pose.orientation, q_rtk);
    double roll_imu, pitch_imu, yaw_rtk, yaw_unused;
    tf::Matrix3x3(q_rtk).getRPY(roll_imu, pitch_imu, yaw_rtk);

    // 2) 提取 IMU roll/pitch
    tf::Quaternion q_imu;
    tf::quaternionMsgToTF(imu_.orientation, q_imu);
    tf::Matrix3x3(q_imu).getRPY(roll_imu, pitch_imu, yaw_unused);

    // 3) 生成融合后的四元数
    tf::Quaternion q_fused = tf::createQuaternionFromRPY(roll_imu, pitch_imu, yaw_rtk);

    // 4) 填回消息
    geometry_msgs::Quaternion q_msg;
    tf::quaternionTFToMsg(q_fused, q_msg);
    odom_.pose.pose.orientation = q_msg;
    pose_.pose.orientation      = q_msg;
    ROS_INFO_STREAM("The yaw is " << yaw_rtk * 180.0 / M_PI);
}

void RTK::PublishRTK_PoseData()
{
    pose_.header.frame_id = "map";
    pose_.header.stamp = ros::Time::now();
    rtk_pose_pub_v13_.publish(pose_);
}

void RTK::PublishRTK_OdometryData()
{   
    odom_.header.stamp = ros::Time::now();
    odom_.header.frame_id = "odom";
    odom_.child_frame_id = "base_link";
    rtk_status_pub_.publish(odom_);
}

void RTK::execCallback(const ros::TimerEvent &e)
{
    if(!has_odom_)
    {
        if(!log_flag_)
        {
            ROS_WARN("\033[1;31m[RTK] No odometry data or No height data received yet. Waiting for odometry data...\033[0m");
            log_flag_ = true; // 只在第一次没有里程计数据时打印一次警告
        }
        return;
    }

    if(config_.rtk.simulation)
    {
        // 直接发布home position数据
        if(!home_position_flag_ && has_height_source_)
        {
            home_position_flag_ = true;
            std_msgs::Bool home_state_msg;
            home_state_msg.data = home_position_flag_; // 假设起飞点状态为true
            home_position.pose = odom_.pose.pose; // 使用里程计数据作为home position
            home_position.pose.position.z = height_source_.pose.position.z;  // 替换高度数据
            home_position.header.stamp = ros::Time::now();
            ROS_INFO("\033[1;32m[RTK] Home position set, ready for takeoff.\033[0m");
            ROS_INFO("\033[1;32m[RTK] Home position is :%lf, %lf , %lf.\033[0m",
                    home_position.pose.position.x,
                    home_position.pose.position.y,
                    home_position.pose.position.z);
        }
        if(home_position_flag_)
        {
            std_msgs::Bool home_state_msg;
            home_state_msg.data = true; // 假设起飞点状态为true
            home_state_pub_.publish(home_state_msg);
            home_position_pub_.publish(home_position);
        }
        return;
    }
    if(navSatFix_.status.status != RTK::RTKSTATE::INVALID_PPS ||
       navSatFix_.status.status != RTK::RTKSTATE::RTK_INIT    ||
       navSatFix_.status.status != RTK::RTKSTATE::RTK_ESTIMATING)
    {
        if(config_.rtk.useFusion)
             AttitudeFromRtkImu();

        if(config_.rtk.PX4_V13)
        {
            PublishRTK_PoseData();
        }
        else if(config_.rtk.PX4_V14)
        {
            PublishRTK_OdometryData();
        }
        // 定位达到cm级，发送home position，并且允许起飞
        if(navSatFix_.status.status == RTK::RTKSTATE::RTK_FIXED && !home_position_flag_ && has_height_source_)
        {
            home_position_flag_ = true;
            std_msgs::Bool home_state_msg;
            home_state_msg.data = home_position_flag_; // 假设起飞点状态为true
            home_position = pose_;  // 使用里程计数据作为home position
            home_position.pose.position.z = height_source_.pose.position.z;  // 替换高度数据
            home_position.header.stamp = ros::Time::now();
            ROS_INFO("\033[1;32m[RTK] Home position set, ready for takeoff.\033[0m");
            ROS_INFO("\033[1;32m[RTK] Home position is :%lf, %lf , %lf.\033[0m",
                    home_position.pose.position.x,
                    home_position.pose.position.y,
                    home_position.pose.position.z);
        }

        if(home_position_flag_)
        {
            std_msgs::Bool home_state_msg;
            home_state_msg.data = home_position_flag_; // 假设起飞点状态为true
            home_state_pub_.publish(home_state_msg);
            home_position_pub_.publish(home_position);
        }
    }
    else
    {
        ROS_WARN("No valid RTK data received.");
    }       
}

} // namespace RTK
