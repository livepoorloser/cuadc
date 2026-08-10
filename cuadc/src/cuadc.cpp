#include "cuadc/cuadc.h"

namespace CUADC
{

inline void CUADC_MultiCopter::changeState(CUADC::CUADC_MultiCopter_FSM new_state)
{
    std::string state_str[9] = {"INIT", "TAKEOFF", "HOVER", "EXEC_WAYPOINT", "EXEC_VISION_SCAN", "EXEC_VISION", "EXEC_TRAJ", "RETURN", "LANDING"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    fsm_state_.Header.stamp = ros::Time::now();
    fsm_state_.fsm_state = state_str[int(new_state)];
    ROS_INFO_STREAM("[STATE]: from " << state_str[pre_s] << " to " << state_str[int(new_state)]);
}

inline bool CUADC_MultiCopter::checkPoint(Eigen::Vector3d &vehicle_poisition, Eigen::Vector3d &check_point, const double accuracy)
{
    if((vehicle_poisition - check_point).norm() > accuracy)
        return false;
    return true;
}

bool CUADC_MultiCopter::isInRectangle(Eigen::Vector3d rect)
{
    if(rect.x() > config_.copter.area_upper_boundary.at(0) || 
       rect.y() > config_.copter.area_upper_boundary.at(1) ||
       rect.x() < config_.copter.area_lower_boundary.at(0)   ||
       rect.y() < config_.copter.area_lower_boundary.at(1))
       return false;
    else
        return true;
}

bool CUADC_MultiCopter::boundaryCheck(const Spline::PolynomialSplinePtr &traj_ptr, const double dt, int piece_idx)
{
    Eigen::Vector3d pos;
    int current_piece = 0;
    for(double t = 0; t <= traj_ptr->getTotalDuration(); t += dt)
    {
        pos = traj_ptr->getStateAndPiece(t, current_piece);
        if(isInRectangle(pos))
            continue;
        else
        {
            piece_idx = current_piece;
            return false;
        }
    }
    return true;
}

void CUADC_MultiCopter::visualize(const ros::Publisher &wps_pub, const ros::Publisher &curve_pub,
                                  const Spline::PolynomialSplinePtr &traj, 
                                  const std::string &wps_nspace1, const std::string &traj_nspace1, 
                                  const int wps_id, const int traj_id)
{
    visualization_msgs::MarkerArray wayPointsMarkers;
    visualization_msgs::MarkerArray trajMarkers;

    ros::Time now = ros::Time::now();

    // --- waypoints (SPHERE_LIST) ---
    visualization_msgs::Marker wps_marker;
    wps_marker.header.stamp = now;
    wps_marker.header.frame_id = "map";
    wps_marker.ns = wps_nspace1;
    wps_marker.id = wps_id;
    wps_marker.type = visualization_msgs::Marker::SPHERE_LIST;
    wps_marker.action = visualization_msgs::Marker::ADD;
    wps_marker.lifetime = ros::Duration(0.2); // 每帧更新，短时间可见即可
    wps_marker.scale.x = 0.15;
    wps_marker.scale.y = 0.15;
    wps_marker.scale.z = 0.15;
    // wps_marker.scale.x = 0.07;
    // wps_marker.scale.y = 0.07;
    // wps_marker.scale.z = 0.07;
    wps_marker.color.r = 1.0;
    wps_marker.color.g = 0.0;
    wps_marker.color.b = 0.0;
    wps_marker.color.a = 1.0;

    // getAllPoint 返回 3 x N 矩阵
    Eigen::MatrixXd wps = traj->getAllPoint();
    int n_pts = wps.cols();
    for (int j = 0; j < n_pts; ++j) {
        geometry_msgs::Point pt;
        pt.x = wps(0, j);
        pt.y = wps(1, j);
        pt.z = wps(2, j);
        wps_marker.points.push_back(pt);
    }
    wayPointsMarkers.markers.push_back(wps_marker);

    // --- trajectory curve (LINE_STRIP) ---
    visualization_msgs::Marker traj_marker;
    traj_marker.header = wps_marker.header;
    traj_marker.ns = traj_nspace1;
    traj_marker.id = traj_id;
    traj_marker.type = visualization_msgs::Marker::LINE_STRIP;
    traj_marker.action = visualization_msgs::Marker::ADD;
    traj_marker.lifetime = ros::Duration(0.2);
    traj_marker.scale.x = 0.06; // line width
    // traj_marker.scale.x = 0.03; // line width
    traj_marker.color.r = 0.0;
    traj_marker.color.g = 0.5;
    traj_marker.color.b = 1.0;
    traj_marker.color.a = 1.0;

    // sample trajectory states
    double dt = 0.02; // 50Hz sampling along trajectory for smooth curve
    double T_total = traj->getTotalDuration();
    if (T_total <= 0) {
        // fallback: just connect waypoints
        for (const auto &p : wps_marker.points) traj_marker.points.push_back(p);
    } else {
        // ensure include t=0
        Eigen::VectorXd X0 = traj->getState(0.0);
        geometry_msgs::Point p0; p0.x = X0(0); p0.y = X0(1); p0.z = X0(2);
        traj_marker.points.push_back(p0);
        for (double t = dt; t <= T_total + 1e-9; t += dt) {
            Eigen::VectorXd X = traj->getState(std::min(t, T_total));
            geometry_msgs::Point pt;
            pt.x = X(0);
            pt.y = X(1);
            pt.z = X(2);
            traj_marker.points.push_back(pt);
        }
    }
    trajMarkers.markers.push_back(traj_marker);

    wps_pub.publish(wayPointsMarkers);
    curve_pub.publish(trajMarkers);
}

inline double CUADC_MultiCopter::SpeedX(double vel_x)
{
	if(vel_x > 0)
		return vel_x = (vel_x > MaxSpeed_X) ? MaxSpeed_X : vel_x;
	else
		return vel_x = (vel_x < -MaxSpeed_X) ? -MaxSpeed_X : vel_x;
}

inline double CUADC_MultiCopter::SpeedY(double vel_y)
{
	if(vel_y > 0)
		return vel_y = (vel_y > MaxSpeed_Y) ? MaxSpeed_Y : vel_y;
	else
		return vel_y = (vel_y < -MaxSpeed_Y) ? -MaxSpeed_Y : vel_y;
}

inline double CUADC_MultiCopter::SpeedZ(double vel_z)
{
	if(vel_z > 0)
		return vel_z = (vel_z > MaxSpeed_Z) ? MaxSpeed_Z : vel_z;
	else
		return vel_z = (vel_z < -MaxSpeed_Z) ? -MaxSpeed_Z : vel_z;
}

Eigen::Vector3d CUADC_MultiCopter::visionBodyControl(Eigen::Vector3d &target_position, double h_des)
{
    body_vision_pid_.err_x_P = target_position.x();
    body_vision_pid_.err_y_P = target_position.y();
    body_vision_pid_.err_z_P = h_des - vehicle_pos_.pose.position.z;
    // body_vision_pid_.err_z_P = config_.copter.vision_height - vehicle_pos_.pose.position.z;

    body_vision_pid_.increase_vel_x_P = body_vision_pid_.KP_X_P * (body_vision_pid_.err_x_P - body_vision_pid_.err_next_x_P) + 
                                        body_vision_pid_.KI_X_P * body_vision_pid_.err_x_P +
                                        body_vision_pid_.KD_X_P * (body_vision_pid_.err_x_P - 2 * body_vision_pid_.err_next_x_P + body_vision_pid_.err_last_x_P);
    body_vision_pid_.increase_vel_y_P = body_vision_pid_.KP_Y_P * (body_vision_pid_.err_y_P - body_vision_pid_.err_next_y_P) + 
                                        body_vision_pid_.KI_Y_P * body_vision_pid_.err_y_P +
                                        body_vision_pid_.KD_Y_P * (body_vision_pid_.err_y_P - 2 * body_vision_pid_.err_next_y_P + body_vision_pid_.err_last_y_P);
    body_vision_pid_.increase_vel_z_P = body_vision_pid_.KP_Z_P * (body_vision_pid_.err_z_P - body_vision_pid_.err_next_z_P) + 
                                        body_vision_pid_.KI_Z_P * body_vision_pid_.err_z_P +
                                        body_vision_pid_.KD_Z_P * (body_vision_pid_.err_z_P - 2 * body_vision_pid_.err_next_z_P + body_vision_pid_.err_last_z_P);
    
    exp_body_vel_.twist.linear.x += body_vision_pid_.increase_vel_x_P;
    exp_body_vel_.twist.linear.y += body_vision_pid_.increase_vel_y_P;
    exp_body_vel_.twist.linear.z += body_vision_pid_.increase_vel_z_P;

    body_vision_pid_.err_last_x_P = body_vision_pid_.err_next_x_P;
    body_vision_pid_.err_next_x_P = body_vision_pid_.err_x_P;

    body_vision_pid_.err_last_y_P = body_vision_pid_.err_next_y_P;
    body_vision_pid_.err_next_y_P = body_vision_pid_.err_y_P;
    
    body_vision_pid_.err_last_z_P = body_vision_pid_.err_next_z_P;
    body_vision_pid_.err_next_z_P = body_vision_pid_.err_z_P;

    exp_body_vel_.twist.linear.x = SpeedX(exp_body_vel_.twist.linear.x);
    exp_body_vel_.twist.linear.y = SpeedY(exp_body_vel_.twist.linear.y);
    exp_body_vel_.twist.linear.z = SpeedZ(exp_body_vel_.twist.linear.z);

    Eigen::Vector3d vel(exp_body_vel_.twist.linear.x, exp_body_vel_.twist.linear.y, exp_body_vel_.twist.linear.z);
    vel = _vehicle_pose_ * vel;
    return vel;
}

Eigen::Vector3d CUADC_MultiCopter::visionGlobalControl(const Eigen::Vector3d &vehicle_position, const Eigen::Vector3d &target_position, double h_des)
{
    global_vision_pid_.err_x_P = target_position.x() - vehicle_position.x();
    global_vision_pid_.err_y_P = target_position.y() - vehicle_position.y();
    global_vision_pid_.err_z_P = h_des - vehicle_position.z();

    global_vision_pid_.increase_vel_x_P = global_vision_pid_.KP_X_P * (global_vision_pid_.err_x_P - global_vision_pid_.err_next_x_P) + 
                                          global_vision_pid_.KI_X_P * global_vision_pid_.err_x_P +
                                          global_vision_pid_.KD_X_P * (global_vision_pid_.err_x_P - 2 * global_vision_pid_.err_next_x_P + global_vision_pid_.err_last_x_P);
    global_vision_pid_.increase_vel_y_P = global_vision_pid_.KP_Y_P * (global_vision_pid_.err_y_P - global_vision_pid_.err_next_y_P) + 
                                          global_vision_pid_.KI_Y_P * global_vision_pid_.err_y_P +
                                          global_vision_pid_.KD_Y_P * (global_vision_pid_.err_y_P - 2 * global_vision_pid_.err_next_y_P + global_vision_pid_.err_last_y_P);
    global_vision_pid_.increase_vel_z_P = global_vision_pid_.KP_Z_P * (global_vision_pid_.err_z_P - global_vision_pid_.err_next_z_P) + 
                                        global_vision_pid_.KI_Z_P * global_vision_pid_.err_z_P +
                                        global_vision_pid_.KD_Z_P * (global_vision_pid_.err_z_P - 2 * global_vision_pid_.err_next_z_P + global_vision_pid_.err_last_z_P);
    
    exp_global_vel_.twist.linear.x += global_vision_pid_.increase_vel_x_P;
    exp_global_vel_.twist.linear.y += global_vision_pid_.increase_vel_y_P;
    exp_global_vel_.twist.linear.z += global_vision_pid_.increase_vel_z_P;

    global_vision_pid_.err_last_x_P = global_vision_pid_.err_next_x_P;
    global_vision_pid_.err_next_x_P = global_vision_pid_.err_x_P;

    global_vision_pid_.err_last_y_P = global_vision_pid_.err_next_y_P;
    global_vision_pid_.err_next_y_P = global_vision_pid_.err_y_P;
    
    global_vision_pid_.err_last_z_P = global_vision_pid_.err_next_z_P;
    global_vision_pid_.err_next_z_P = global_vision_pid_.err_z_P;

    exp_global_vel_.twist.linear.x = SpeedX(exp_global_vel_.twist.linear.x);
    exp_global_vel_.twist.linear.y = SpeedY(exp_global_vel_.twist.linear.y);
    exp_global_vel_.twist.linear.z = SpeedZ(exp_global_vel_.twist.linear.z);

    Eigen::Vector3d vel(exp_global_vel_.twist.linear.x, exp_global_vel_.twist.linear.y, exp_global_vel_.twist.linear.z);

    return vel;
}

void CUADC_MultiCopter::Init_paramters()
{
    if(config_.copter.hover_wayPoint.size() % 4 != 0)
    {
        ROS_WARN("Please check your hover_wayPoint in paramters.yaml!");
        ROS_BREAK();
    }
    if(config_.copter.wayPoint.size() % 4 != 0)
    {
        ROS_WARN("Please check your wayPoint in paramters.yaml!");
        ROS_BREAK();
    }
    config_.copter.wayPointNum = config_.copter.wayPoint.size() / 4;
    if(config_.copter.wayPointNum == 0)
    {
        ROS_WARN("Please check your wayPoint in paramters.yaml! wayPointNum cannot be zero!");
        ROS_BREAK();
    }
    if(config_.copter.maxHeight < config_.copter.minHeight)
    {
        ROS_WARN("Please check your maxHeight in paramters.yaml!");
        ROS_BREAK();
    }
    if(config_.copter.maxHeight < 0 || config_.copter.minHeight < 0)
    {
        ROS_WARN("Please check your Height in paramters.yaml!");
        ROS_BREAK();
    }
    if(config_.copter.return_wayPoint.size() % 4 != 0)
    {
        ROS_WARN("Please check your return_wayPoint in paramters.yaml!");
        ROS_BREAK();
    }

    if(config_.copter.visionPoint.size() % 4 != 0)
    {
        ROS_WARN("Please check your visionPoint in paramters.yaml!");
        ROS_BREAK();
    }

    config_.copter.visionWayPointNum = config_.copter.visionPoint.size() / 4;

    if(config_.copter.vision_traj_generate_flag)
        if(config_.copter.visionPoint.size() % 4 != 0)
        {
            ROS_WARN("Please check your visionPoint in paramters.yaml!, \nIf you want to use the interpolation, \nthe number of the visionPoint must greater than or equal to 2");
            ROS_BREAK();
        }
    
    if(config_.copter.hover_accuracy < 0 || config_.copter.return_accuracy < 0 || config_.copter.exec_accuracy < 0)
    {
        ROS_WARN("Please check your accuracy in paramters.yaml!");
        ROS_BREAK();
    }
    if(config_.copter.vision_time < 0)
    {
        ROS_WARN("Please check your vision_time in paramters.yaml!");
        ROS_BREAK();
    }

    if(config_.copter.vision_height > config_.copter.maxHeight)
    {
        ROS_WARN("Please check your vision_height in paramters.yaml!");
        config_.copter.vision_height = config_.copter.maxHeight;
        ROS_WARN_STREAM("Set vision height height : " << config_.copter.maxHeight);
    }
    else if(config_.copter.vision_height < config_.copter.minHeight)
    {
        ROS_WARN("Please check your vision_height in paramters.yaml!");
        config_.copter.vision_height = config_.copter.minHeight;
        ROS_WARN_STREAM("Set vision height : " << config_.copter.minHeight);
    }

    if(config_.copter.drop_height > config_.copter.maxHeight)
    {
        ROS_WARN("Please check your drop_height in paramters.yaml!");
        config_.copter.drop_height = config_.copter.maxHeight;
        ROS_WARN_STREAM("Set drop height height : " << config_.copter.maxHeight);
    }
    else if(config_.copter.drop_height < config_.copter.minHeight)
    {
        ROS_WARN("Please check your drop_height in paramters.yaml!");
        config_.copter.drop_height = config_.copter.minHeight;
        ROS_WARN_STREAM("Set drop height : " << config_.copter.minHeight);
    }

    hover_wayPoint_ << config_.copter.hover_wayPoint.at(0), config_.copter.hover_wayPoint.at(1), config_.copter.hover_wayPoint.at(2), config_.copter.hover_wayPoint.at(3);
    if(hover_wayPoint_(2) > config_.copter.maxHeight)
    {
        ROS_WARN("Please check your hover_wayPoint z in paramters.yaml!");
        hover_wayPoint_(2) = config_.copter.maxHeight;
        ROS_WARN_STREAM("Set hover wayPoint height : " << config_.copter.maxHeight);
    }
    else if(hover_wayPoint_(2) < config_.copter.minHeight)
    {
        ROS_INFO_STREAM("hover_wayPoint_(2)" << hover_wayPoint_(2));
        ROS_WARN("Please check your hover_wayPoint z in paramters.yaml!");
        hover_wayPoint_(2) = config_.copter.minHeight;
        ROS_WARN_STREAM("Set hover wayPoint height : " << config_.copter.minHeight);
    }
    returnPoint_ << config_.copter.return_wayPoint.at(0), config_.copter.return_wayPoint.at(1), config_.copter.return_wayPoint.at(2), config_.copter.return_wayPoint.at(3);
    if(returnPoint_(2) > config_.copter.maxHeight)
    {
        ROS_WARN("Please check your returnPoint z in paramters.yaml!");
        returnPoint_(2) = config_.copter.maxHeight;
        ROS_WARN_STREAM("Set return wayPoint height : " << config_.copter.maxHeight);
    }
    else if(returnPoint_(2) < config_.copter.minHeight)
    {
        ROS_INFO_STREAM("returnPoint_(2)" << returnPoint_(2));
        ROS_WARN("Please check your returnPoint z in paramters.yaml!");
        returnPoint_(2) = config_.copter.minHeight;
        ROS_WARN_STREAM("Set return wayPoint height : " << config_.copter.minHeight);
    }

    if(config_.copter.exec_traj_generate_flag)
        if(config_.copter.exec_traj_generate_index.at(1) - config_.copter.exec_traj_generate_index.at(0) < 2)
        {
            ROS_WARN("Please check your exec_traj_generate_index in paramters.yaml!");
            // ROS_BREAK();
        }

    // hover_wayPoint_ << config_.copter.hover_wayPoint.at(0), config_.copter.hover_wayPoint.at(1), config_.copter.hover_wayPoint.at(2), config_.copter.hover_wayPoint.at(3);
    // returnPoint_ << config_.copter.return_wayPoint.at(0), config_.copter.return_wayPoint.at(1), config_.copter.return_wayPoint.at(2), config_.copter.return_wayPoint.at(3);
    
    exp_body_vel_.twist.linear.x = 0, exp_body_vel_.twist.linear.y = 0, exp_body_vel_.twist.linear.z = 0;
    exp_global_vel_.twist.linear.x = 0, exp_global_vel_.twist.linear.y = 0, exp_global_vel_.twist.linear.z = 0;
    Eigen::Vector4d pos;
    for(uint32_t i = 0; i < config_.copter.wayPointNum; ++i)
    {
        if(config_.copter.wayPoint.at(i*4+2) > config_.copter.maxHeight)
            config_.copter.wayPoint.at(i*4+2) = config_.copter.maxHeight;
        else if(config_.copter.wayPoint.at(i*4+2) < config_.copter.minHeight)
            config_.copter.wayPoint.at(i*4+2) = config_.copter.minHeight;
        pos << config_.copter.wayPoint.at(i*4), config_.copter.wayPoint.at(i*4+1), config_.copter.wayPoint.at(i*4+2), config_.copter.wayPoint.at(i*4+3);
        wayPoint_.push_back(pos);
    }

    for(uint32_t i = 0; i < config_.copter.visionWayPointNum; ++i)
    {
        if(config_.copter.visionPoint.at(i*4+2) > config_.copter.maxHeight)
            config_.copter.visionPoint.at(i*4+2) = config_.copter.maxHeight;
        else if(config_.copter.visionPoint.at(i*4+2) < config_.copter.minHeight)
            config_.copter.visionPoint.at(i*4+2) = config_.copter.minHeight;
        pos << config_.copter.visionPoint.at(i*4), config_.copter.visionPoint.at(i*4+1), config_.copter.visionPoint.at(i*4+2), config_.copter.visionPoint.at(i*4+3);
        vision_wayPoint_.push_back(pos);
    }

    // 初始化轨迹生成器
    vision_minco_ptr_ = std::make_unique<Spline::PolynomialSpline>(3, 1.5);
    exec_minco_ptr_ = std::make_unique<Spline::PolynomialSpline>(3, 1.5);

    // 动态调参
    static dynamic_reconfigure::Server<cuadc::pidConfig> server_;
    static dynamic_reconfigure::Server<cuadc::pidConfig>::CallbackType func_;

    func_ = boost::bind(&CUADC_MultiCopter::PidTuning, this, _1);
    server_.setCallback(func_);

    R_enu_flu_ = Eigen::Matrix3d::Identity();

    home_position_sign_.data = false;
    body_ellipse_detect_sign_.data = false;
    MaxSpeed_X = config_.vision_point.MaxSpeed_X;
    MaxSpeed_Y = config_.vision_point.MaxSpeed_Y;
    vision_h_des_ = config_.copter.vision_height;

    control_piont_.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    control_piont_.type_mask = mavros_msgs::PositionTarget::IGNORE_VX | 
                               mavros_msgs::PositionTarget::IGNORE_VY |
                               mavros_msgs::PositionTarget::IGNORE_VZ |
                               mavros_msgs::PositionTarget::IGNORE_AFX |
                               mavros_msgs::PositionTarget::IGNORE_AFY |
                               mavros_msgs::PositionTarget::IGNORE_AFZ |
                               mavros_msgs::PositionTarget::IGNORE_YAW_RATE;

    vel_control_.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    vel_control_.type_mask = mavros_msgs::PositionTarget::IGNORE_VX | 
                             mavros_msgs::PositionTarget::IGNORE_VY |
                             mavros_msgs::PositionTarget::IGNORE_VZ |
                             mavros_msgs::PositionTarget::IGNORE_AFX |
                             mavros_msgs::PositionTarget::IGNORE_AFY |
                             mavros_msgs::PositionTarget::IGNORE_AFZ |
                             mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    fsm_state_.fsm_state = "INIT";
    exec_state_ = CUADC_MultiCopter_FSM::INIT;

    vision_traj_generate_flag_ = false;
    exec_traj_generate_flag_ = false;
    
    has_vehicle_pos_ = false;
    hover_time_sign_ = false;
    current_point_start_sign_ = false;
    return_point_start_sign_ = false;
    vision_time_sign_ = false;
    drop_target1_flag_ = false, drop_target2_flag_ = false;
    global_target1_sign_ = false, global_target2_sign_ = false;
    global1_first_flag_ = false, global2_first_flag_ = false;
    servo1_time_flag_ = false, servo2_time_flag_ = false, all_servo_time_flag = false;
    height_decrease_sign_ = false;
    external_visual_done_msg_.data = false;
    external_visual_done_latched_ = false;
    external_visual_done_time_sign_ = false;
    current_idx_ = 0;
    vision_current_idx_ = 0;
}

void CUADC_MultiCopter::Init_subscriber()
{
    if(config_.vehicle_pose.useGPS_RTK)
        vehicle_pose_sub_ = nh_.subscribe<nav_msgs::Odometry>(config_.vehicle_pose.subscribe_GPS_RTK_topic, 1, &CUADC_MultiCopter::GPS_RTK_vheiclePoseCallBack, this, ros::TransportHints().tcpNoDelay());
    else
        vehicle_pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>(config_.vehicle_pose.subscribe_Vision, 1, &CUADC_MultiCopter::visionPoseCallBack, this, ros::TransportHints().tcpNoDelay());

    body_target1_sub_ = nh_.subscribe<geometry_msgs::Point>(config_.vision_point.subscribe_body_point1, 1, &CUADC_MultiCopter::BodyTargetCallBack_1, this, ros::TransportHints().tcpNoDelay());
    body_target2_sub_ = nh_.subscribe<geometry_msgs::Point>(config_.vision_point.subscribe_body_point2, 1, &CUADC_MultiCopter::BodyTargetCallBack_2, this, ros::TransportHints().tcpNoDelay());
    global_target1_sub_ = nh_.subscribe<geometry_msgs::Point>(config_.vision_point.subscribe_Global_point1, 1, &CUADC_MultiCopter::GlobalTargetCallBack_1, this, ros::TransportHints().tcpNoDelay());
    global_target2_sub_ = nh_.subscribe<geometry_msgs::Point>(config_.vision_point.subscribe_Global_point2, 1, &CUADC_MultiCopter::GlobalTargetCallBack_2, this, ros::TransportHints().tcpNoDelay());

    body1_detect_sub = nh_.subscribe<std_msgs::Bool>("ellipse/body/detect1", 1, &CUADC_MultiCopter::BodyEllipseDetectCallback_1, this, ros::TransportHints().tcpNoDelay());
    body2_detect_sub = nh_.subscribe<std_msgs::Bool>("ellipse/body/detect2", 1, &CUADC_MultiCopter::BodyEllipseDetectCallback_2, this, ros::TransportHints().tcpNoDelay());
    global1_detect_sub = nh_.subscribe<std_msgs::Bool>("ellipse/global/detect1", 1, &CUADC_MultiCopter::GlobalEllipseDetectCallback_1, this, ros::TransportHints().tcpNoDelay());
    global2_detect_sub = nh_.subscribe<std_msgs::Bool>("ellipse/global/detect2", 1, &CUADC_MultiCopter::GlobalEllipseDetectCallback_2, this, ros::TransportHints().tcpNoDelay());

    home_position_sub = nh_.subscribe<geometry_msgs::PoseStamped>("cuadc/home_position", 1, &CUADC_MultiCopter::HomePositionCallback, this, ros::TransportHints().tcpNoDelay());
    home_poistion_state_sub_ = nh_.subscribe<std_msgs::Bool>("cuadc/home_state", 1, &CUADC_MultiCopter::homePositionStateCallback, this, ros::TransportHints().tcpNoDelay());

    if(config_.copter.external_visual_control)
    {
        external_visual_done_sub_ = nh_.subscribe<std_msgs::Bool>(
            config_.copter.external_visual_done_topic, 1,
            &CUADC_MultiCopter::ExternalVisualDoneCallback, this,
            ros::TransportHints().tcpNoDelay());
        ROS_INFO_STREAM("[CUADC] External visual controller enabled. done topic: "
                        << config_.copter.external_visual_done_topic);
    }
}

void CUADC_MultiCopter::Init_publisher()
{
    control_pub_ = nh_.advertise<mavros_msgs::PositionTarget>(config_.copter.publish_control, 1);
    
    vel_pub_ = nh_.advertise<geometry_msgs::TwistStamped>(config_.copter.publish_vel_control, 1);

    servo1_pub_ = nh_.advertise<std_msgs::Bool>("ServoControl1", 1);
    
    servo2_pub_ = nh_.advertise<std_msgs::Bool>("ServoControl2", 1);

    fsm_pub_ = nh_.advertise<fsm_msgs::fsm>("cuadc/fsm", 1);

    exec_traj_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("exec/traj", 10);
    
    exec_wps_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("exec/wps", 10);
    
    vision_traj_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("vision/traj", 10);
    
    vision_wps_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("vision/wps", 10);
    
    boundary_pub_ = nh_.advertise<visualization_msgs::Marker>("boundary", 10);

    ecec_Timer_ = nh_.createTimer(ros::Duration(ros::Rate(config_.ControlRate)), &CUADC_MultiCopter::execCallback, this);

    fsm_Timer_ = nh_.createTimer(ros::Duration(ros::Rate(config_.ControlRate)), &CUADC_MultiCopter::execStatePubCallback, this);
}

void CUADC_MultiCopter::PidTuning(cuadc::pidConfig &config)
{
    global_vision_pid_.KP_X_P = config.KP_X_P;
    body_vision_pid_.KP_X_P = config.KP_X_P;

    global_vision_pid_.KI_X_P = config.KI_X_P;
    body_vision_pid_.KI_X_P = config.KI_X_P;

    global_vision_pid_.KD_X_P = config.KD_X_P;
    body_vision_pid_.KD_X_P = config.KD_X_P;

    global_vision_pid_.KP_Y_P = config.KP_Y_P;
    body_vision_pid_.KP_Y_P = config.KP_Y_P;

    global_vision_pid_.KI_Y_P = config.KI_Y_P;
    body_vision_pid_.KI_Y_P = config.KI_Y_P;

    global_vision_pid_.KD_Y_P = config.KD_Y_P;
    body_vision_pid_.KD_Y_P = config.KD_Y_P;

    global_vision_pid_.KP_Z_P = config.KP_Z_P;
    body_vision_pid_.KP_Z_P = config.KP_Z_P;

    global_vision_pid_.KI_Z_P = config.KI_Z_P;
    body_vision_pid_.KI_Z_P = config.KI_Z_P;

    global_vision_pid_.KD_Z_P = config.KD_Z_P;
    body_vision_pid_.KD_Z_P = config.KD_Z_P;

    MaxSpeed_X = config.MaxSpeed_X;
    MaxSpeed_Y = config.MaxSpeed_Y;
    MaxSpeed_Z = config.MaxSpeed_Z;
}

void CUADC_MultiCopter::HomePositionCallback(const geometry_msgs::PoseStampedConstPtr &msg)
{
    home_position_ = *msg;
    _home_position_ << home_position_.pose.position.x, home_position_.pose.position.y, home_position_.pose.position.z;
    Eigen::Quaterniond q_enu_flu(home_position_.pose.orientation.w, home_position_.pose.orientation.x, home_position_.pose.orientation.y, home_position_.pose.orientation.z);
    R_enu_flu_ = q_enu_flu.toRotationMatrix();

    tf::Quaternion quat;
    tf::quaternionMsgToTF(msg->pose.orientation, quat);
    double r, p;
    tf::Matrix3x3(quat).getRPY(r, p, home_yaw_);
}

void CUADC_MultiCopter::homePositionStateCallback(const std_msgs::BoolConstPtr &msg)
{
    home_position_sign_ = *msg;
}

void CUADC_MultiCopter::BodyEllipseDetectCallback_1(const std_msgs::BoolConstPtr &msg)
{
    body_ellipse_detect_sign_ = *msg;
    body_target1_flag_ = *msg;
}

void CUADC_MultiCopter::BodyEllipseDetectCallback_2(const std_msgs::BoolConstPtr &msg)
{
    body_ellipse_detect_sign_ = *msg;
    body_target2_flag_ = *msg;
}

void CUADC_MultiCopter::GlobalEllipseDetectCallback_1(const std_msgs::BoolConstPtr &msg)
{
    if(exec_state_ == CUADC_MultiCopter_FSM::EXEC_VISION || exec_state_ == CUADC_MultiCopter_FSM::EXEC_VISION_SCAN)
    {
        global_target1_flag_ = *msg;
        if(global_target1_flag_.data)
            global_target1_sign_ = true;
    }
}

void CUADC_MultiCopter::GlobalEllipseDetectCallback_2(const std_msgs::BoolConstPtr &msg)
{
    if(exec_state_ == CUADC_MultiCopter_FSM::EXEC_VISION || exec_state_ == CUADC_MultiCopter_FSM::EXEC_VISION_SCAN)
    {
        global_target2_flag_ = *msg;
        if(global_target2_flag_.data)
            global_target2_sign_ = true;
    }
}

void CUADC_MultiCopter::GPS_RTK_vheiclePoseCallBack(const nav_msgs::OdometryConstPtr &msg)
{
    vehicle_pos_.pose = msg->pose.pose;
    _vehicle_poisition_ <<  vehicle_pos_.pose.position.x, vehicle_pos_.pose.position.y, vehicle_pos_.pose.position.z;
    Eigen::Quaterniond q_wb(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    _vehicle_pose_ = q_wb;
    has_vehicle_pos_ = true;

    // 提取四元数
    tf::Quaternion quat;
    tf::quaternionMsgToTF(msg->pose.pose.orientation, quat);
    
    // 将四元数转换为欧拉角
    tf::Matrix3x3(quat).getRPY(roll_, pitch_, yaw_);
}

void CUADC_MultiCopter::visionPoseCallBack(const geometry_msgs::PoseStampedConstPtr &msg)
{
    vehicle_pos_ = *msg;
    _vehicle_poisition_ <<  vehicle_pos_.pose.position.x, vehicle_pos_.pose.position.y, vehicle_pos_.pose.position.z;
    Eigen::Quaterniond q_wb(msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z);
    _vehicle_pose_ = q_wb;
    has_vehicle_pos_ = true;

    // 提取四元数
    tf::Quaternion quat;
    tf::quaternionMsgToTF(msg->pose.orientation, quat);
    
    // 将四元数转换为欧拉角
    tf::Matrix3x3(quat).getRPY(roll_, pitch_, yaw_);
}

void CUADC_MultiCopter::BodyTargetCallBack_1(const geometry_msgs::PointConstPtr &msg)
{
    body_vision_target1_ = *msg;
    _body_vision_target1_ << body_vision_target1_.x ,body_vision_target1_.y , body_vision_target1_.z;
}

void CUADC_MultiCopter::BodyTargetCallBack_2(const geometry_msgs::PointConstPtr &msg)
{
    body_vision_target2_ = *msg;
    _body_vision_target2_ << body_vision_target2_.x ,body_vision_target2_.y , body_vision_target2_.z;
}

void CUADC_MultiCopter::GlobalTargetCallBack_1(const geometry_msgs::PointConstPtr &msg)
{
    if(exec_state_ == CUADC_MultiCopter_FSM::EXEC_VISION || exec_state_ == CUADC_MultiCopter_FSM::EXEC_VISION_SCAN)
    {
        global_vision_target1_ = *msg;
        _global_vision_target1_ << global_vision_target1_.x, global_vision_target1_.y, global_vision_target1_.z;
    }
}

void CUADC_MultiCopter::GlobalTargetCallBack_2(const geometry_msgs::PointConstPtr &msg)
{
    if(exec_state_ == CUADC_MultiCopter_FSM::EXEC_VISION || exec_state_ == CUADC_MultiCopter_FSM::EXEC_VISION_SCAN)
    {
        global_vision_target2_ = *msg;
        _global_vision_target2_ << global_vision_target2_.x, global_vision_target2_.y, global_vision_target2_.z;
    }
}

void CUADC_MultiCopter::ExternalVisualDoneCallback(const std_msgs::BoolConstPtr &msg)
{
    external_visual_done_msg_ = *msg;
    // Latch only the positive edge. A later false message from the visual node
    // must not cancel a completion already received in the current visual stage.
    if(msg->data)
        external_visual_done_latched_ = true;
}

void CUADC_MultiCopter::execCallback(const ros::TimerEvent &e)
{
    switch (exec_state_)
    {
        // 检查
        case CUADC_MultiCopter_FSM::INIT:
        {
            if(!has_vehicle_pos_ || !home_position_sign_.data)
                return;
            changeState(CUADC_MultiCopter_FSM::TAKEOFF);
            break;
        }
        case CUADC_MultiCopter_FSM::TAKEOFF:
        {
            Eigen::Vector3d current_point(hover_wayPoint_.x(), hover_wayPoint_.y(), hover_wayPoint_.z());
            current_point = R_enu_flu_ * current_point + _home_position_;
            if(checkPoint(_vehicle_poisition_, current_point, config_.copter.hover_accuracy))
                changeState(CUADC_MultiCopter_FSM::HOVER);
            control_piont_.position.x = current_point.x();
            control_piont_.position.y = current_point.y();
            control_piont_.position.z = current_point.z();
            control_piont_.yaw = home_yaw_;
            control_pub_.publish(control_piont_);
            break;
        }
        case CUADC_MultiCopter_FSM::HOVER:
        {
            Eigen::Vector3d current_point(hover_wayPoint_.x(), hover_wayPoint_.y(), hover_wayPoint_.z());
            current_point = R_enu_flu_ * current_point + _home_position_;
            if(checkPoint(_vehicle_poisition_, current_point, config_.copter.hover_accuracy))
            {
                if(!hover_time_sign_)
                {
                    current_point_start_ = ros::Time::now();
                    hover_time_sign_ = true;
                }
                else if(ros::Time::now() - current_point_start_ >= ros::Duration(hover_wayPoint_(3)))
                {
                    changeState(CUADC_MultiCopter_FSM::EXEC_WAYPOINT);
                    hover_time_sign_ = false;
                }
            }
            control_piont_.position.x = current_point.x();
            control_piont_.position.y = current_point.y();
            control_piont_.position.z = current_point.z();
            control_piont_.yaw = home_yaw_;
            control_pub_.publish(control_piont_);
            break;
        }
        case CUADC_MultiCopter_FSM::EXEC_WAYPOINT:
        {
            if(current_idx_ == config_.copter.wayPointNum)
            {
                changeState(CUADC_MultiCopter_FSM::RETURN);
                return;
            }

            Eigen::Vector3d current_point(wayPoint_.at(current_idx_).x(), wayPoint_.at(current_idx_).y(), wayPoint_.at(current_idx_).z());
            current_point = R_enu_flu_ * current_point + _home_position_;
            if(checkPoint(_vehicle_poisition_, current_point, config_.copter.exec_accuracy))
            {
                if(!current_point_start_sign_)
                {
                    current_point_start_ = ros::Time::now();
                    current_point_start_sign_ = true;
                }
                else if(ros::Time::now() - current_point_start_ >= ros::Duration(wayPoint_.at(current_idx_)(3)))
                {
                    // 进入下一个航点
                    current_idx_++;
                    // 进入轨迹跟踪
                    if(config_.copter.exec_traj_generate_flag && current_idx_ == config_.copter.exec_traj_generate_index.at(0))
                    {
                        changeState(CUADC_MultiCopter_FSM::EXEC_TRAJ);
                        current_point_start_sign_ = false;
                        return;
                    }
                    // 所有点执行完毕，返航
                    if(current_idx_ == config_.copter.wayPointNum)
                    {
                        changeState(CUADC_MultiCopter_FSM::RETURN);
                        current_point_start_sign_ = false;
                        return;
                    }
                    // 判断该该航点是否要执行视觉
                    if(current_idx_ == config_.copter.exec_visionPoint)
                    {
                        changeState(CUADC_MultiCopter_FSM::EXEC_VISION_SCAN);
                        current_point_start_sign_ = false;
                        return;
                    }
                }
            }
            control_piont_.position.x = current_point.x();
            control_piont_.position.y = current_point.y();
            control_piont_.position.z = current_point.z();
            control_piont_.yaw = home_yaw_;
            control_pub_.publish(control_piont_);
            break;
        }
        // 执行视觉扫描
        case CUADC_MultiCopter_FSM::EXEC_VISION_SCAN:
        {
            // 先执行视觉扫描
            if(!config_.copter.vision_traj_generate_flag)
            {
                Eigen::Vector3d current_point = vision_wayPoint_.at(vision_current_idx_).head<3>();
                current_point = R_enu_flu_ * current_point + _home_position_;
                if(checkPoint(_vehicle_poisition_, current_point, config_.copter.exec_accuracy))
                {
                    if(!current_point_start_sign_)
                    {
                        current_point_start_ = ros::Time::now();
                        current_point_start_sign_ = true;
                    }
                    else if(ros::Time::now() - current_point_start_ >= ros::Duration(vision_wayPoint_.at(vision_current_idx_)(3)))
                    {
                        vision_current_idx_++;
                        current_point_start_sign_ = false;
                        if(vision_current_idx_ == config_.copter.visionWayPointNum)
                        {
                            changeState(CUADC_MultiCopter_FSM::EXEC_VISION);
                            return;
                        }
                    }
                }
                control_piont_.position.x = current_point.x();
                control_piont_.position.y = current_point.y();
                control_piont_.position.z = current_point.z();
                control_piont_.yaw = home_yaw_;
                control_pub_.publish(control_piont_);
            }
            else    // 轨迹生成并且跟踪该轨迹
            {
                if(!vision_traj_generate_flag_) // 从未生成过轨迹，则生成轨迹
                {
                    vision_current_idx_ = config_.copter.visionWayPointNum - 1;
                    std::vector<Eigen::Vector3d> all_point;
                    all_point.push_back(_vehicle_poisition_);
                    Eigen::Vector3d current_point;
                    for(size_t i = 0; i < vision_wayPoint_.size(); ++i)
                    {
                        // 进行坐标转换
                        current_point << vision_wayPoint_.at(i).x(), vision_wayPoint_.at(i).y(), vision_wayPoint_.at(i).z();
                        current_point = R_enu_flu_ * current_point + _home_position_;
                        all_point.push_back(current_point);
                    }
                    Eigen::MatrixXd wayPoint(3, static_cast<int>(vision_wayPoint_.size()) - 1);
                    Eigen::VectorXd time_vec(static_cast<int>(vision_wayPoint_.size()));

                    Eigen::Matrix<double, 3, 3> startState, targetState;
                    startState.setZero();
                    targetState.setZero();
                    startState.col(0) = all_point.front();
                    targetState.col(0) = all_point.back();

                    for(size_t i = 1; i < all_point.size() - 1; ++i)
                        wayPoint.col(i - 1) = all_point.at(i);

                    double dis;
                    for(size_t i = 0; i < all_point.size() - 1; ++i)
                    {
                        dis = (all_point.at(i) - all_point.at(i + 1)).norm();
                        if(dis <= pow(config_.copter.traj_max_velocity, 2) / config_.copter.traj_max_acceleration)
                        {
                            time_vec(i) = 2.0 * sqrt(dis / config_.copter.traj_max_acceleration);
                        }
                        else
                        {
                            time_vec(i) = dis / config_.copter.traj_max_velocity;
                        }
                    }
                    vision_minco_ptr_->SetParam(startState, targetState, time_vec.rows());
                    vision_minco_ptr_->generate(wayPoint, time_vec);
                    vision_traj_generate_flag_ = true;
                    traj_start_time_ = ros::Time::now();
                }

                double t = (ros::Time::now() - traj_start_time_).toSec();
                if(t <= vision_minco_ptr_->getTotalDuration())
                {
                    auto pos = vision_minco_ptr_->getState(t, 0);
                    control_piont_.position.x = pos.x();
                    control_piont_.position.y = pos.y();
                    control_piont_.position.z = pos.z();
                    auto vel = vision_minco_ptr_->getState(t, 1);
                    control_piont_.velocity.x = vel.x();
                    control_piont_.velocity.y = vel.y();
                    control_piont_.velocity.z = vel.z();
                    auto acc = vision_minco_ptr_->getState(t, 2);
                    control_piont_.acceleration_or_force.x = acc.x();
                    control_piont_.acceleration_or_force.y = acc.y();
                    control_piont_.acceleration_or_force.z = acc.z();
                    control_piont_.yaw = home_yaw_;
                    control_pub_.publish(control_piont_);
                }
                else
                {
                    Eigen::Vector3d last_point = vision_minco_ptr_->getAllPoint().col(vision_minco_ptr_->getAllPoint().cols() - 1);
                    if(checkPoint(_vehicle_poisition_, last_point, config_.copter.exec_accuracy))
                    {
                        if(!current_point_start_sign_)
                        {
                            current_point_start_ = ros::Time::now();
                            current_point_start_sign_ = true;
                        }
                        else if(ros::Time::now() - current_point_start_ >= ros::Duration(vision_wayPoint_.at(vision_current_idx_)(3)))
                        {
                            vision_current_idx_++;
                            current_point_start_sign_ = false;
                            if(vision_current_idx_ == config_.copter.visionWayPointNum)
                            {
                                changeState(CUADC_MultiCopter_FSM::EXEC_VISION);
                                return;
                            }
                        }
                    }
                    control_piont_.position.x = last_point.x();
                    control_piont_.position.y = last_point.y();
                    control_piont_.position.z = last_point.z();
                    control_piont_.yaw = home_yaw_;
                    control_pub_.publish(control_piont_);
                }
            }
            break;
        }
        // 执行视觉伺服控制
        case CUADC_MultiCopter_FSM::EXEC_VISION:
        {
            // Optional independent pixel-PID visual controller. This branch is
            // enabled only by the new visual-drop YAML; legacy launches keep the
            // original bucket controller below unchanged.
            if(config_.copter.external_visual_control)
            {
                const ros::Time now = ros::Time::now();
                if(!vision_time_sign_)
                {
                    vision_time_start_ = now;
                    vision_time_sign_ = true;
                    external_visual_done_latched_ = false;
                    external_visual_done_time_sign_ = false;
                    ROS_INFO("[CUADC] Waiting for external visual-drop controller...");
                }

                if(external_visual_done_latched_)
                {
                    if(!external_visual_done_time_sign_)
                    {
                        external_visual_done_time_ = now;
                        external_visual_done_time_sign_ = true;
                        ROS_INFO("[CUADC] External visual-drop completion received.");
                    }
                    else if(now - external_visual_done_time_ >=
                            ros::Duration(config_.copter.external_visual_exit_delay))
                    {
                        ROS_INFO("[CUADC] External visual stage finished; continuing waypoints.");
                        vision_time_sign_ = false;
                        external_visual_done_latched_ = false;
                        external_visual_done_time_sign_ = false;
                        current_point_start_sign_ = false;
                        changeState(CUADC_MultiCopter_FSM::EXEC_WAYPOINT);
                    }
                }
                else if(now - vision_time_start_ >=
                        ros::Duration(config_.copter.external_visual_timeout))
                {
                    ROS_WARN("[CUADC] External visual stage timed out; continuing without automatic drop.");
                    vision_time_sign_ = false;
                    external_visual_done_time_sign_ = false;
                    current_point_start_sign_ = false;
                    changeState(CUADC_MultiCopter_FSM::EXEC_WAYPOINT);
                }
                break;
            }

            if(config_.copter.vision_pid_debug)
                vision_time_start_ = ros::Time::now();
            if(!vision_time_sign_ && !config_.copter.vision_pid_debug)
            {
                vision_time_start_ = ros::Time::now();
                vision_time_sign_ = true;
            }
            else if(ros::Time::now() - vision_time_start_ >= ros::Duration(config_.copter.vision_time) && !config_.copter.vision_pid_debug && !all_servo_time_flag) // 超时
            {
                ROS_INFO("\033[1;31m[Copter] Put the all bottles\033[0m");
                std_msgs::Bool servo_sign;
                servo_sign.data = true;
                servo1_pub_.publish(servo_sign);    // 舵机1投放
                servo2_pub_.publish(servo_sign);    // 舵机2投放
                all_servo_time_flag = true;
                all_servo_time_start_ = ros::Time::now();
            }
            else if(all_servo_time_flag && ros::Time::now() - all_servo_time_start_ > ros::Duration(3))
            {
                changeState(EXEC_WAYPOINT);
            }
            
            // 进行视觉控制
            // 先对1目标进行控制
            if(!drop_target1_flag_) // 1未投放
            {
                // 先用绝对坐标进行控制
                Eigen::Vector3d target;
                if(global_target1_sign_ && !global1_first_flag_)
                {
                    target << _global_vision_target1_.x(), _global_vision_target1_.y(), config_.copter.vision_height;
                    global1_first_flag_ = checkPoint(_vehicle_poisition_, target, config_.copter.vision_rought_hover_accuracy);
                    control_piont_.position.x = target.x();
                    control_piont_.position.y = target.y();
                    control_piont_.position.z = target.z();
                    control_piont_.yaw = home_yaw_;
                    control_pub_.publish(control_piont_);
                }
                else if(body_target1_flag_.data) // 收到相对坐标
                {
                    mix_time_start_ = ros::Time::now();
                    global_target1_sign_ = true;    // 计算得到全局坐标
                    target = _body_vision_target1_;
                    // std::cout << "target1.head<2>().norm() : " << target.head<2>().norm() << std::endl;
                    if(target.head<2>().norm() < config_.copter.height_decrease_accuracy && !height_decrease_sign_)
                    {
                        vision_h_des_ = config_.copter.drop_height;
                        height_decrease_sign_ = true;
                    }
                    else if(target.head<2>().norm() <= config_.copter.drop_accuracy && !servo1_time_flag_ && std::fabs(_vehicle_poisition_.z() - config_.copter.drop_height) < 0.1)
                    {
                        ROS_INFO("\033[1;32m[Copter] Put the first bottle\033[0m");
                        std_msgs::Bool servo_sign;
                        servo_sign.data = true;
                        for(size_t i = 0; i < 20; ++i)
                            servo1_pub_.publish(servo_sign);
                        servo1_time_start_ = ros::Time::now();
                        servo1_time_flag_ = true;
                    }
                    else if(ros::Time::now() - servo1_time_start_ >= ros::Duration(3.0) && servo1_time_flag_ && !config_.copter.vision_pid_debug)
                    {
                        drop_target1_flag_ = true;
                        height_decrease_sign_ = false;
                    }
                    Eigen::Vector3d vel = visionBodyControl(_body_vision_target1_, vision_h_des_);
                    geometry_msgs::TwistStamped vel_;
                    vel_.twist.linear.x = vel.x();
                    vel_.twist.linear.y = vel.y();
                    vel_.twist.linear.z = vel.z();
                    vel_pub_.publish(vel_);
                }
                else    // 当前未收到相对坐标/全局坐标
                {   
                    if(global_target1_sign_)    // 之前收到过全局坐标
                    {
                        if(ros::Time::now() - mix_time_start_ >= ros::Duration(0.2))
                        {
                            Eigen::Vector3d vel = visionGlobalControl(_vehicle_poisition_, _global_vision_target1_, vision_h_des_);
                            geometry_msgs::TwistStamped vel_;
                            vel_.twist.linear.x = vel.x();
                            vel_.twist.linear.y = vel.y();
                            vel_.twist.linear.z = vel.z();
                            vel_pub_.publish(vel_);
                        }
                        else
                        {
                            control_piont_.position.x = _vehicle_poisition_.x();
                            control_piont_.position.y = _vehicle_poisition_.y();
                            control_piont_.position.z = vision_h_des_;
                            control_piont_.yaw = home_yaw_;
                            control_pub_.publish(control_piont_);
                        }
                    }
                    else    // 悬停
                    {
                        control_piont_.position = vehicle_pos_.pose.position;
                        control_piont_.position.z = config_.copter.vision_height;
                        control_pub_.publish(control_piont_);
                    }
                }
            }
            else if(!drop_target2_flag_)
            {
                // 先用绝对坐标进行控制
                Eigen::Vector3d target;
                if(global_target2_sign_ && !global2_first_flag_)
                {
                    target << _global_vision_target2_.x(), _global_vision_target2_.y(), config_.copter.vision_height;
                    global2_first_flag_ = checkPoint(_vehicle_poisition_, target, config_.copter.vision_rought_hover_accuracy);
                    control_piont_.position.x = target.x();
                    control_piont_.position.y = target.y();
                    control_piont_.position.z = target.z();
                    vision_h_des_ = target.z();
                    control_piont_.yaw = home_yaw_;
                    control_pub_.publish(control_piont_);
                }
                else if(body_target2_flag_.data) // 收到相对坐标
                {
                    mix_time_start_ = ros::Time::now();
                    global_target2_sign_ = true;    // 计算得到全局坐标
                    target = _body_vision_target2_;
                    // std::cout << "target2.head<2>().norm() : " << target.head<2>().norm() << std::endl;
                    if(target.head<2>().norm() < config_.copter.height_decrease_accuracy && !height_decrease_sign_)
                    {
                        vision_h_des_ = config_.copter.drop_height;
                        height_decrease_sign_ = true;
                    }
                    else if(target.head<2>().norm() <= config_.copter.drop_accuracy && !servo2_time_flag_ && std::fabs(_vehicle_poisition_.z() - config_.copter.drop_height) < 0.1)
                    {
                        ROS_INFO("\033[1;32m[Copter] Put the second bottle\033[0m");
                        std_msgs::Bool servo_sign;
                        servo_sign.data = true;
                        for(size_t i = 0; i < 20; ++i)
                            servo2_pub_.publish(servo_sign);
                        servo2_time_start_ = ros::Time::now();
                        servo2_time_flag_ = true;
                    }
                    else if(ros::Time::now() - servo1_time_start_ >= ros::Duration(3.0) && servo2_time_flag_ && !config_.copter.vision_pid_debug)
                    {
                        drop_target2_flag_ = true;
                        height_decrease_sign_ = false;
                    }
                    Eigen::Vector3d vel = visionBodyControl(_body_vision_target2_, vision_h_des_);
                    geometry_msgs::TwistStamped vel_;
                    vel_.twist.linear.x = vel.x();
                    vel_.twist.linear.y = vel.y();
                    vel_.twist.linear.z = vel.z();
                    vel_pub_.publish(vel_);
                }
                else    // 当前未收到相对坐标/全局坐标
                {   
                    if(global_target2_sign_)    // 之前收到过全局坐标
                    {
                        if(ros::Time::now() - mix_time_start_ >= ros::Duration(0.2))
                        {
                            Eigen::Vector3d vel = visionGlobalControl(_vehicle_poisition_, _global_vision_target2_, vision_h_des_);
                            geometry_msgs::TwistStamped vel_;
                            vel_.twist.linear.x = vel.x();
                            vel_.twist.linear.y = vel.y();
                            vel_.twist.linear.z = vel.z();
                            vel_pub_.publish(vel_);
                        }
                        else
                        {
                            control_piont_.position.x = _vehicle_poisition_.x();
                            control_piont_.position.y = _vehicle_poisition_.y();
                            control_piont_.position.z = vision_h_des_;
                            control_piont_.yaw = home_yaw_;
                            control_pub_.publish(control_piont_);
                        }
                    }
                    else
                    {
                        control_piont_.position = vehicle_pos_.pose.position;
                        control_piont_.position.z = config_.copter.vision_height;
                        control_pub_.publish(control_piont_);
                    }
                }
            }
            else
                changeState(EXEC_WAYPOINT);

            break;
        }
        // 执行轨迹
        case CUADC_MultiCopter_FSM::EXEC_TRAJ:
        {
            if(!exec_traj_generate_flag_)   // 生成轨迹
            {
                current_idx_ = config_.copter.exec_traj_generate_index.at(1);
                std::vector<Eigen::Vector3d> all_point;
                all_point.push_back(_vehicle_poisition_);
                Eigen::Vector3d current_point;
                for(size_t i = config_.copter.exec_traj_generate_index.at(0); 
                           i <= config_.copter.exec_traj_generate_index.at(1); ++i)
                {
                    // 进行坐标转换
                    current_point << wayPoint_.at(i).x(), wayPoint_.at(i).y(), wayPoint_.at(i).z();
                    current_point = R_enu_flu_ * current_point + _home_position_;
                    all_point.push_back(current_point);
                }
                
                Eigen::Matrix<double, 3, 3> startState, targetState;
                startState.setZero();
                targetState.setZero();
                startState.col(0) = all_point.front();
                targetState.col(0) = all_point.back();

                Eigen::MatrixXd wayPoint(3, static_cast<int>(all_point.size()) - 2);
                Eigen::VectorXd time_vec(static_cast<int>(all_point.size()) - 1);

                for(size_t i = 1; i < all_point.size() - 1; ++i)
                    wayPoint.col(i - 1) = all_point.at(i);

                double dis;
                for(size_t i = 0; i < all_point.size() - 1; ++i)
                {
                    dis = (all_point.at(i) - all_point.at(i + 1)).norm();
                    if(dis <= pow(config_.copter.traj_max_velocity, 2) / config_.copter.traj_max_acceleration)
                    {
                        time_vec(i) = 2.0 * sqrt(dis / config_.copter.traj_max_acceleration);
                    }
                    else
                    {
                        time_vec(i) = dis / config_.copter.traj_max_velocity;
                    }
                }
                exec_minco_ptr_->SetParam(startState, targetState, time_vec.rows());
                exec_minco_ptr_->generate(wayPoint, time_vec);
                exec_traj_generate_flag_ = true;
                traj_start_time_ = ros::Time::now();
            }
            double t = (ros::Time::now() - traj_start_time_).toSec();
            if(t <= exec_minco_ptr_->getTotalDuration())
            {
                auto pos = exec_minco_ptr_->getState(t, 0);
                control_piont_.position.x = pos.x();
                control_piont_.position.y = pos.y();
                control_piont_.position.z = pos.z();
                auto vel = exec_minco_ptr_->getState(t, 1);
                control_piont_.velocity.x = vel.x();
                control_piont_.velocity.y = vel.y();
                control_piont_.velocity.z = vel.z();
                auto acc = exec_minco_ptr_->getState(t, 2);
                control_piont_.acceleration_or_force.x = acc.x();
                control_piont_.acceleration_or_force.y = acc.y();
                control_piont_.acceleration_or_force.z = acc.z();
                control_piont_.yaw = home_yaw_;
                control_pub_.publish(control_piont_);
            }
            else
            {
                // 改变状态机
                Eigen::Vector3d last_point = exec_minco_ptr_->getAllPoint().col(exec_minco_ptr_->getAllPoint().cols() - 1);
                if(checkPoint(_vehicle_poisition_, last_point, config_.copter.exec_accuracy))
                {
                    if(!current_point_start_sign_)
                    {
                        current_point_start_ = ros::Time::now();
                        current_point_start_sign_ = true;
                    }
                    else if(ros::Time::now() - current_point_start_ >= ros::Duration(wayPoint_.at(current_idx_)(3)))
                    {
                        current_idx_++;
                        current_point_start_sign_ = false;
                        changeState(CUADC_MultiCopter_FSM::EXEC_WAYPOINT);
                        return;
                    }
                }
                control_piont_.position.x = last_point.x();
                control_piont_.position.y = last_point.y();
                control_piont_.position.z = last_point.z();
                control_piont_.yaw = home_yaw_;
                control_pub_.publish(control_piont_);
            }
            break;
        }
        // 返航
        case CUADC_MultiCopter_FSM::RETURN:
        {
            Eigen::Vector3d current_point_tmp = returnPoint_.block<3, 1>(0, 0);
            current_point_tmp = R_enu_flu_ * current_point_tmp + _home_position_;
            Eigen::Vector3d current_point = _home_position_;
            current_point(2) = current_point_tmp(2);
            if(checkPoint(_vehicle_poisition_, current_point, config_.copter.return_accuracy))
            {
                if(!return_point_start_sign_)
                {
                    return_point_start_ = ros::Time::now();
                    return_point_start_sign_ = true;
                }
                if(ros::Time::now() - return_point_start_ >= ros::Duration(returnPoint_(3)))
                {
                    changeState(CUADC_MultiCopter_FSM::LANDING);
                }
            }
            control_piont_.position.x = current_point.x();
            control_piont_.position.y = current_point.y();
            control_piont_.position.z = current_point.z();
            // control_piont_.yaw = yaw_;
            control_piont_.yaw = home_yaw_;
            control_pub_.publish(control_piont_);
            break;
        }
        // 降落
        case CUADC_MultiCopter_FSM::LANDING:
        {
            break;
        }

    }
}

void CUADC_MultiCopter::execStatePubCallback(const ros::TimerEvent &e)
{
    fsm_pub_.publish(fsm_state_);
    if(vision_traj_generate_flag_)
        visualize(vision_wps_pub_, vision_traj_pub_, vision_minco_ptr_, "vision_traj", "vision_wps", 0, 0);
    if(exec_traj_generate_flag_)
        visualize(exec_wps_pub_, exec_traj_pub_, exec_minco_ptr_, "exec_traj", "exec_wps", 1, 1);

    if(boundary_pub_.getNumSubscribers() > 0)
    {
        Eigen::Vector3d upper_boundary(config_.copter.area_upper_boundary.at(0), config_.copter.area_upper_boundary.at(1), 0);
        Eigen::Vector3d lower_boundary(config_.copter.area_lower_boundary.at(0), config_.copter.area_lower_boundary.at(1), 0);
        visualization_msgs::Marker boundaryMarker;

        boundaryMarker.id = 0;
        boundaryMarker.type = visualization_msgs::Marker::LINE_LIST;
        boundaryMarker.header.stamp = ros::Time::now();
        boundaryMarker.header.frame_id = "map";
        boundaryMarker.pose.orientation.w = 1.00;
        boundaryMarker.action = visualization_msgs::Marker::ADD;
        boundaryMarker.ns = "boundary";
        boundaryMarker.color.r = 0.30;
        boundaryMarker.color.g = 1.00;
        boundaryMarker.color.b = 0.00;
        boundaryMarker.color.a = 1.00;
        boundaryMarker.scale.x = 0.1;
        

        Eigen::Vector3d p1, p2, p3, p4;
        p1(0) = lower_boundary.x();
        p1(1) = lower_boundary.y();
        p1(2) = 0.0;

        p3(0) = upper_boundary.x();
        p3(1) = upper_boundary.y();
        p3(2) = 0.0;

        p2(0) = p1.x();
        p2(1) = p3.y();
        p2(2) = 0.0;

        p4(0) = p3.x();
        p4(1) = p1.y();
        p4(2) = 0.0;

        p1 = R_enu_flu_ * p1 + _home_position_;
        p2 = R_enu_flu_ * p2 + _home_position_;
        p3 = R_enu_flu_ * p3 + _home_position_;
        p4 = R_enu_flu_ * p4 + _home_position_;

        geometry_msgs::Point _p_1, _p_2, _p_3, _p_4;
        _p_1.x = p1.x();
        _p_1.y = p1.y();

        _p_2.x = p2.x();
        _p_2.y = p2.y();

        _p_3.x = p3.x();
        _p_3.y = p3.y();
        
        _p_4.x = p4.x();
        _p_4.y = p4.y();


        boundaryMarker.points.emplace_back(_p_1);
        boundaryMarker.points.emplace_back(_p_2);

        boundaryMarker.points.emplace_back(_p_2);
        boundaryMarker.points.emplace_back(_p_3);


        boundaryMarker.points.emplace_back(_p_3);
        boundaryMarker.points.emplace_back(_p_4);

        boundaryMarker.points.emplace_back(_p_4);
        boundaryMarker.points.emplace_back(_p_1);

        boundary_pub_.publish(boundaryMarker);
    }

}

} // namespace CUADC
