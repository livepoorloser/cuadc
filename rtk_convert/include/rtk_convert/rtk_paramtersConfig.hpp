#pragma once

#include <ros/ros.h>
#include <string>
#include <vector>

namespace RTK{

class RTKConfig
{
public:
    struct RTK
    {
        bool PX4_V13;
        bool PX4_V14;
        bool useFusion;
        bool LOG_ENABLE;
        std::string Subscribe_RTK_topic;
        std::string Subscribe_Pose_topic;
        double Rate;
        bool simulation; // 是否为仿真模式
    };
    

    RTKConfig(){};
    ~RTKConfig(){};
    void getParamters(const ros::NodeHandle &nh);
    RTK rtk;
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
};

void RTKConfig::getParamters(const ros::NodeHandle &nh)
{
    read_essential_param(nh, "RTK/PX4_V13", rtk.PX4_V13);
    read_essential_param(nh, "RTK/PX4_V14", rtk.PX4_V14);
    read_essential_param(nh, "RTK/Subscribe_RTK_topic", rtk.Subscribe_RTK_topic);
    read_essential_param(nh, "RTK/Subscribe_Pose_topic", rtk.Subscribe_Pose_topic);
    read_essential_param(nh, "RTK/useFusion", rtk.useFusion);
    read_essential_param(nh, "RTK/Rate", rtk.Rate);
    read_essential_param(nh, "RTK/LOG_ENABLE", rtk.LOG_ENABLE);
    read_essential_param(nh, "RTK/simulation", rtk.simulation);
    if(rtk.PX4_V13 && rtk.PX4_V14)
    {
        ROS_ERROR("RTKConfig: PX4_V13 and PX4_V14 cannot be both true!");
        ROS_BREAK();
    }
}

} // namespace CUADC
