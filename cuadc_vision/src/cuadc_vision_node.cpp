#include <ros/ros.h>
#include <cuadc_vision/cuadc_vision.h>
#include <opencv2/highgui/highgui.hpp>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "cuadc_vision");
    ros::NodeHandle nh("~");
    CUADC::CameraConfig config;
    config.getParamters(nh);
    cv::namedWindow("IMGAE COLOR VIEWER", cv::WINDOW_NORMAL);
    cv::resizeWindow("IMGAE COLOR VIEWER", 800, 600);
    cv::startWindowThread();
    AAMED aam(config.camera.height, config.camera.width);
    ros::NodeHandle nh_;
    CUADC::Camera camera(nh_, config, aam);
    ros::spin();
    return 0;
}
