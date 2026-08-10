#pragma once

#include <ros/ros.h>
#include <string>
#include <vector>

namespace CUADC{

class CUADCConfig
{
public:
    struct MulitiCopter
    {
        std::vector<double> hover_wayPoint;
        std::vector<double> wayPoint;
        std::vector<double> return_wayPoint;
        int wayPointNum;
        int visionWayPointNum;
        double maxHeight;
        double minHeight;
        std::vector<double> visionPoint; // 视觉点集
        double vision_height;
        double drop_height;
        double vision_rought_hover_accuracy;
        double height_decrease_accuracy;
        double drop_accuracy;
        double hover_accuracy, return_accuracy, exec_accuracy;
        int exec_visionPoint;

        bool vision_traj_generate_flag, exec_traj_generate_flag;
        double traj_max_velocity, traj_max_acceleration;
        std::vector<int> exec_traj_generate_index;
        std::vector<double> area_upper_boundary, area_lower_boundary;

        std::string publish_control;
        std::string publish_vel_control;
        double vision_time;
        bool vision_pid_debug;

        // External visual-drop controller (optional, disabled in legacy configs)
        bool external_visual_control;
        std::string external_visual_done_topic;
        double external_visual_timeout;
        double external_visual_exit_delay;
    };

    struct VehiclePose
    {
        bool useGPS_RTK, useVision;
        std::string subscribe_GPS_RTK_topic;
        std::string subscribe_Vision;
    };

    struct VisionPoint
    {
        std::string subscribe_body_point1;
        std::string subscribe_body_point2;
        std::string subscribe_Global_point1;
        std::string subscribe_Global_point2;
        double MaxSpeed_X, MaxSpeed_Y;
    };


    MulitiCopter copter;
    VehiclePose vehicle_pose;
    struct VisionPoint vision_point;
    int ControlRate;

    CUADCConfig(){};
    ~CUADCConfig(){};
    void getParamters(const ros::NodeHandle &nh);
private:
    template <typename TName, typename TVal>
	void read_essential_param(const ros::NodeHandle &nh, const TName &name, TVal &val)
	{
		if (nh.getParam(name, val))
		{
			// pass
		}
		else
		{
			ROS_ERROR_STREAM("Read param: " << name << " failed.");
			ROS_BREAK();
		}
	};

    template <typename TName, typename TVal>
    void read_optional_param(const ros::NodeHandle &nh, const TName &name, TVal &val, const TVal &default_val)
    {
        if (!nh.getParam(name, val))
        {
            val = default_val;
            ROS_WARN_STREAM("Optional param " << name << " not set, using default: " << default_val);
        }
    };
};

void CUADCConfig::getParamters(const ros::NodeHandle &nh)
{
    read_essential_param(nh, "CUADCMulitiCopter/hover_wayPoint", copter.hover_wayPoint);
    read_essential_param(nh, "CUADCMulitiCopter/wayPoint", copter.wayPoint);
    read_essential_param(nh, "CUADCMulitiCopter/return_wayPoint", copter.return_wayPoint);
    read_essential_param(nh, "CUADCMulitiCopter/maxHeight", copter.maxHeight);
    read_essential_param(nh, "CUADCMulitiCopter/minHeight", copter.minHeight);
    read_essential_param(nh, "CUADCMulitiCopter/vision_point", copter.visionPoint);
    read_essential_param(nh, "CUADCMulitiCopter/vision_height", copter.vision_height);
    read_essential_param(nh, "CUADCMulitiCopter/drop_height", copter.drop_height);
    read_essential_param(nh, "CUADCMulitiCopter/height_decrease_accuracy", copter.height_decrease_accuracy);
    read_essential_param(nh, "CUADCMulitiCopter/drop_accuracy", copter.drop_accuracy);
    read_essential_param(nh, "CUADCMulitiCopter/vision_rought_hover_accuracy", copter.vision_rought_hover_accuracy);
    read_essential_param(nh, "CUADCMulitiCopter/hover_accuracy", copter.hover_accuracy);
    read_essential_param(nh, "CUADCMulitiCopter/return_accuracy", copter.return_accuracy);
    read_essential_param(nh, "CUADCMulitiCopter/exec_accuracy", copter.exec_accuracy);
    read_essential_param(nh, "CUADCMulitiCopter/exec_visionPoint", copter.exec_visionPoint);
    
    read_essential_param(nh, "CUADCMulitiCopter/vision_traj_generate_flag", copter.vision_traj_generate_flag);
    read_essential_param(nh, "CUADCMulitiCopter/exec_traj_generate_flag", copter.exec_traj_generate_flag);
    read_essential_param(nh, "CUADCMulitiCopter/traj_max_velocity", copter.traj_max_velocity);
    read_essential_param(nh, "CUADCMulitiCopter/traj_max_acceleration", copter.traj_max_acceleration);
    read_essential_param(nh, "CUADCMulitiCopter/exec_traj_generate_index", copter.exec_traj_generate_index);
    read_essential_param(nh, "CUADCMulitiCopter/area_upper_boundary", copter.area_upper_boundary);
    read_essential_param(nh, "CUADCMulitiCopter/area_lower_boundary", copter.area_lower_boundary);

    read_essential_param(nh, "CUADCMulitiCopter/publish_control", copter.publish_control);
    read_essential_param(nh, "CUADCMulitiCopter/publish_vel_control", copter.publish_vel_control);
    read_essential_param(nh, "CUADCMulitiCopter/vision_time", copter.vision_time);
    read_essential_param(nh, "CUADCMulitiCopter/vision_pid_debug", copter.vision_pid_debug);

    read_optional_param(nh, "CUADCMulitiCopter/external_visual_control",
                        copter.external_visual_control, false);
    read_optional_param(nh, "CUADCMulitiCopter/external_visual_done_topic",
                        copter.external_visual_done_topic, std::string("visual_drop/done"));
    read_optional_param(nh, "CUADCMulitiCopter/external_visual_timeout",
                        copter.external_visual_timeout, copter.vision_time);
    read_optional_param(nh, "CUADCMulitiCopter/external_visual_exit_delay",
                        copter.external_visual_exit_delay, 1.0);

    read_essential_param(nh, "VehiclePose/useGPS_RTK", vehicle_pose.useGPS_RTK);
    read_essential_param(nh, "VehiclePose/useVision", vehicle_pose.useVision);
    read_essential_param(nh, "VehiclePose/subscribe_GPS_RTK_topic", vehicle_pose.subscribe_GPS_RTK_topic);
    read_essential_param(nh, "VehiclePose/subscribe_Vision", vehicle_pose.subscribe_Vision);
    
    read_essential_param(nh, "VisionPoint/subscribe_body_point1", vision_point.subscribe_body_point1);
    read_essential_param(nh, "VisionPoint/subscribe_body_point2", vision_point.subscribe_body_point2);
    read_essential_param(nh, "VisionPoint/subscribe_Global_point1", vision_point.subscribe_Global_point1);
    read_essential_param(nh, "VisionPoint/subscribe_Global_point2", vision_point.subscribe_Global_point2);
    read_essential_param(nh, "VisionPoint/MaxSpeed_X", vision_point.MaxSpeed_X);
    read_essential_param(nh, "VisionPoint/MaxSpeed_Y", vision_point.MaxSpeed_Y);

    read_essential_param(nh, "ControlRate", ControlRate);
}

} // namespace CUADC
