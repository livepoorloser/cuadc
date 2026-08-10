#pragma once

#include <ros/ros.h>

#include "paramtersConfig.hpp"
#include "polynomial_spline.hpp"

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <nav_msgs/Odometry.h>
#include <std_msgs/Bool.h>
#include <fsm_msgs/fsm.h>
#include <tf/transform_datatypes.h>
#include <dynamic_reconfigure/server.h>
#include <cuadc/pidConfig.h>

#include <Eigen/Eigen>

namespace CUADC{

enum CUADC_MultiCopter_FSM
{
    INIT,
    TAKEOFF,
    HOVER,
    EXEC_WAYPOINT,
    EXEC_VISION_SCAN,
    EXEC_VISION,
    EXEC_TRAJ,
    RETURN,
    LANDING
};

struct PID
{
    double KP_X_P = 0.15, KI_X_P = 0.00015, KD_X_P = 0.045;
    double KP_Y_P = 0.15, KI_Y_P = 0.00015, KD_Y_P = 0.045;
    double KP_Z_P = 0.15, KI_Z_P = 0.00015, KD_Z_P = 0.045;

	double err_x_P = 0;     double err_last_x_P = 0;		double err_next_x_P = 0;
	double err_y_P = 0;     double err_last_y_P = 0;		double err_next_y_P = 0;
	double err_z_P = 0;     double err_last_z_P = 0;		double err_next_z_P = 0;
	double increase_vel_x_P = 0, increase_vel_y_P = 0, increase_vel_z_P = 0;
};

class CUADC_MultiCopter
{
private:
    CUADCConfig config_;
    
    // 轨迹生成
    Spline::PolynomialSplinePtr exec_minco_ptr_, vision_minco_ptr_;
    ros::Time traj_start_time_;
    bool vision_traj_generate_flag_;
    bool exec_traj_generate_flag_;
    
    mavros_msgs::PositionTarget control_piont_;
    mavros_msgs::PositionTarget vel_control_;

    geometry_msgs::PoseStamped home_position_;
    Eigen::Vector3d _home_position_;
    std_msgs::Bool home_position_sign_;
    double home_yaw_;
    geometry_msgs::PoseStamped vehicle_pos_;
    double roll_, pitch_, yaw_;

    geometry_msgs::Point currentPoint_, nextPoint_;
    Eigen::Vector4d hover_wayPoint_;    bool hover_time_sign_;
    std::vector<Eigen::Vector4d> wayPoint_;
    Eigen::Vector3d _vehicle_poisition_;
    Eigen::Quaterniond _vehicle_pose_; Eigen::Matrix3d R_enu_flu_;
    ros::Time current_point_start_; bool current_point_start_sign_;
    int current_idx_;

    geometry_msgs::Point body_vision_target1_, global_vision_target1_;   ros::Time vision_time_start_;    bool vision_time_sign_;
    geometry_msgs::Point body_vision_target2_, global_vision_target2_;
    Eigen::Vector3d _body_vision_target1_, _global_vision_target1_;     // 最终执行坐标点
    Eigen::Vector3d _body_vision_target2_, _global_vision_target2_;     // 最终执行坐标点
    std_msgs::Bool body_ellipse_detect_sign_, global_ellipse_detect_sign_;
    
    std_msgs::Bool body_target1_flag_, body_target2_flag_;
    std_msgs::Bool global_target1_flag_, global_target2_flag_;
    bool drop_target1_flag_, drop_target2_flag_;    // true表示已投放，falst表示未投放
    bool global_target1_sign_, global_target2_sign_; // 用于记录global是否传送过来
    bool global1_first_flag_, global2_first_flag_;   // 执行视觉控制的时候，这个标志位表示使用了全局坐标进行控制，粗略的靠近该点
    int vision_current_idx_;            // 视觉扫描点索引
    std::vector<Eigen::Vector4d> vision_wayPoint_;  // 视觉扫描点
    // 舵机投放时间
    ros::Time servo1_time_start_;
    ros::Time servo2_time_start_;
    ros::Time all_servo_time_start_;
    bool servo1_time_flag_, servo2_time_flag_, all_servo_time_flag;

    Eigen::Vector4d returnPoint_; ros::Time return_point_start_; bool return_point_start_sign_;

    bool height_decrease_sign_;    // 标志
    
    /* PID Control */
    PID global_vision_pid_;
    PID body_vision_pid_;
    double vision_h_des_;   // 视觉控制下的飞机期望高度
    ros::Time mix_time_start_;

    /* Max Velocity */
    double MaxSpeed_X, MaxSpeed_Y, MaxSpeed_Z;
    
    geometry_msgs::TwistStamped exp_body_vel_;
    geometry_msgs::TwistStamped exp_global_vel_;

    ros::NodeHandle nh_;

    ros::Publisher control_pub_;
    ros::Publisher vel_pub_;
    ros::Publisher fsm_pub_;
    ros::Publisher servo1_pub_;
    ros::Publisher servo2_pub_;
    ros::Publisher exec_traj_pub_;
    ros::Publisher exec_wps_pub_;
    ros::Publisher vision_traj_pub_;
    ros::Publisher vision_wps_pub_;
    ros::Publisher boundary_pub_;

    ros::Subscriber home_position_sub;
    ros::Subscriber vehicle_pose_sub_;
    ros::Subscriber home_poistion_state_sub_;
    ros::Subscriber body_target1_sub_;
    ros::Subscriber body_target2_sub_;
    ros::Subscriber global_target1_sub_;
    ros::Subscriber global_target2_sub_;
    ros::Subscriber body1_detect_sub;
    ros::Subscriber body2_detect_sub;
    ros::Subscriber global1_detect_sub;
    ros::Subscriber global2_detect_sub;
    ros::Subscriber external_visual_done_sub_;

    std_msgs::Bool external_visual_done_msg_;
    bool external_visual_done_latched_;
    bool external_visual_done_time_sign_;
    ros::Time external_visual_done_time_;

    void PidTuning(cuadc::pidConfig &config);

    void HomePositionCallback(const geometry_msgs::PoseStampedConstPtr &msg);
    void homePositionStateCallback(const std_msgs::BoolConstPtr &msg);
    void BodyEllipseDetectCallback_1(const std_msgs::BoolConstPtr &msg);
    void BodyEllipseDetectCallback_2(const std_msgs::BoolConstPtr &msg);
    void GlobalEllipseDetectCallback_1(const std_msgs::BoolConstPtr &msg);
    void GlobalEllipseDetectCallback_2(const std_msgs::BoolConstPtr &msg);
    void GPS_RTK_vheiclePoseCallBack(const nav_msgs::OdometryConstPtr &msg);
    void visionPoseCallBack(const geometry_msgs::PoseStampedConstPtr &msg);
    void BodyTargetCallBack_1(const geometry_msgs::PointConstPtr &msg);
    void BodyTargetCallBack_2(const geometry_msgs::PointConstPtr &msg);
    void GlobalTargetCallBack_1(const geometry_msgs::PointConstPtr &msg);
    void GlobalTargetCallBack_2(const geometry_msgs::PointConstPtr &msg);
    void ExternalVisualDoneCallback(const std_msgs::BoolConstPtr &msg);
    void execCallback(const ros::TimerEvent &e);
    void execStatePubCallback(const ros::TimerEvent &e);

    ros::Timer ecec_Timer_;
    ros::Timer fsm_Timer_;
    bool has_vehicle_pos_;

    CUADC_MultiCopter_FSM exec_state_;
    fsm_msgs::fsm fsm_state_;

    void Init_paramters();
    void Init_subscriber();
    void Init_publisher();
    inline double SpeedX(double vel_x);
    inline double SpeedY(double vel_y);
    inline double SpeedZ(double vel_z);
    Eigen::Vector3d visionBodyControl(Eigen::Vector3d &target_position, double h_des);
    Eigen::Vector3d visionGlobalControl(const Eigen::Vector3d &vehicle_position, const Eigen::Vector3d &target_position, double h_des);
    inline void changeState(CUADC::CUADC_MultiCopter_FSM new_state);
    inline bool checkPoint(Eigen::Vector3d &vehicle_poisition, Eigen::Vector3d &check_point, const double accuracy);

    // 检查是否在地图内
    bool isInRectangle(Eigen::Vector3d rect);
    // 边界检查
    bool boundaryCheck(const Spline::PolynomialSplinePtr &traj_ptr, const double dt, int piece_idx);
    void visualize(const ros::Publisher &wps_pub, const ros::Publisher &curve_pub,
                    const Spline::PolynomialSplinePtr &traj, 
                    const std::string &wps_nspace1, const std::string &traj_nspace1, 
                    const int wps_id, const int traj_id);
public:
    CUADC_MultiCopter(ros::NodeHandle &nh, CUADCConfig config):config_(config), nh_(nh)
    {
        Init_paramters();
        Init_subscriber();
        Init_publisher();
    };
    ~CUADC_MultiCopter(){};
};

} // namespace name
