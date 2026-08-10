#include <ros/ros.h>
#include <rtk_convert/rtk_convert.h>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "rtk_convert_node");
    ros::NodeHandle nh("~");
    RTK::RTKConfig config;
    config.getParamters(nh);
    ros::NodeHandle nh_;
    RTK::RTK rtk(nh_, config);
    ros::spin();
    return 0;
}
