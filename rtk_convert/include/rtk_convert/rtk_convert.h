#pragma once

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Imu.h>
#include <mavros_msgs/CompanionProcessStatus.h>
#include <iostream>
#include <std_msgs/Bool.h>
#include "rtk_paramtersConfig.hpp"

namespace RTK{

class RTK
{
public:

enum RTKSTATE
{
    RTK_INIT = 0,           // 初始化，定位精度在m级
    SPS = 1,                // 单点定位，定位精度在m级
    DGPS = 2,               // 差分定位，定位精度在dm
    INVALID_PPS = 3,        // 无效的PPS信号，定位精度未知
    RTK_FIXED = 4,          // RTK固定解，定位精度在cm级
    RTK_FLOAT = 5,          // RTK浮点解，定位精度在dm级
    RTK_ESTIMATING = 6      // RTK估计中，定位精度未知
};


private:

    static const uint8_t MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY = 197;
    static const uint8_t MAV_STATE_ACTIVE                = 4;
    static const uint8_t MAV_STATE_CRITICAL              = 5;
    static const uint8_t MAV_STATE_FLIGHT_TERMINATION    = 8;

    int8_t last_rtk_state_ = RTKSTATE::RTK_INIT; // 上一次RTK状态
    bool first_rtk_state_ = false; // 第一次RTK状态标志

    RTKConfig config_;

    ros::NodeHandle nh_;
    ros::Publisher rtk_pose_pub_v13_;       // 发布RTK姿态数据，适用于PX4 v1.13版本(FLU坐标系)
    ros::Publisher rtk_odom_pub_v14_;       // 发布RTK里程计数据，适用于PX4 v1.14版本(FLU坐标系)
    ros::Publisher rtk_status_pub_;         // 发布定位状态数据，适用于PX4 v1.14版本 
    ros::Publisher home_state_pub_;         // 起飞点状态发布
    ros::Publisher home_position_pub_;      // 起飞点状态发布

    ros::Subscriber rtk_navSatFix_sub_;     // 订阅卫星定位数据
    ros::Subscriber rtk_sub_;               // 订阅RTK定位数据
    ros::Subscriber pose_sub_;              // 订阅mavros发给机载电脑的定位数据，用于获得北醒TOF激光雷达的定稿数据
    ros::Subscriber imu_sub_;               // 订阅IMU数据  

    ros::Timer ecec_Timer_;                 // 定时器，用于定时执行任务

    sensor_msgs::NavSatFix navSatFix_;          // 存储卫星NavSatFix消息
    nav_msgs::Odometry odom_;                   // 存储定位Odometry消息
    geometry_msgs::PoseStamped pose_;           // 存储定位PoseStamped消息
    geometry_msgs::PoseStamped home_position;   // 存储home_position数据
    sensor_msgs::Imu imu_;                      // 存储飞控IMU消息

    geometry_msgs::PoseStamped height_source_;  // home position高度来源
    bool has_height_source_ = false;            // 是否收到高度数据

    bool home_position_flag_ = false;           // home position标志，起飞点标志

    bool has_odom_ = false; // 是否有里程计数据
    bool log_flag_ = false; // 日志标志

    void NavSatFixCallback(const sensor_msgs::NavSatFixConstPtr &msg);
    void RTKCallback(const nav_msgs::OdometryConstPtr &msg);
    void PoseCallback(const geometry_msgs::PoseStampedConstPtr &msg);
    void ImuCallback(const sensor_msgs::ImuConstPtr &msg);
    void execCallback(const ros::TimerEvent &e);

    void InitPublisher();
    void InitSubscriber();

    void LOG();
    void AttitudeFromRtkImu();
    void PublishRTK_PoseData();
    void PublishRTK_OdometryData();
public: 
    RTK(ros::NodeHandle &nh, RTKConfig config) : nh_(nh), config_(config)
    {
        InitPublisher();
        InitSubscriber();
    };
    ~RTK(){};
};

    
}