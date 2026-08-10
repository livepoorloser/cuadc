#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <iostream>
#include <std_msgs/Bool.h>
#include <Eigen/Eigen>

nav_msgs::Odometry odom;
void odomCallback(const nav_msgs::OdometryConstPtr &msg)
{
    odom = *msg;
}


std_msgs::Bool input1_flag;
void input1Callback(const std_msgs::BoolConstPtr &msg)
{
    input1_flag = *msg;
}

std_msgs::Bool input2_flag;
void input2Callback(const std_msgs::BoolConstPtr &msg)
{
    input2_flag = *msg;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "compute_yaw");
    ros::NodeHandle nh;
    ros::Subscriber odom_sub = nh.subscribe<nav_msgs::Odometry>("navOdometry", 10, odomCallback);
    ros::Subscriber input1_sub = nh.subscribe<std_msgs::Bool>("input1", 1, input1Callback);
    ros::Subscriber input2_sub = nh.subscribe<std_msgs::Bool>("input2", 1, input2Callback);
    ros::Rate rate(20);
    int input1, input2;
    bool input1_sign = false, input2_sign = false;
    Eigen::Vector2d p1, p2;
    double yaw;
    bool log_flag = false;
    while(ros::ok())
    {   
        // std::cout << "loop" << std::endl;
        if(input1_flag.data == true && !input1_sign)
        {
            input1_sign = true;
            p1 << odom.pose.pose.position.x, odom.pose.pose.position.y;
        }
        else if(input2_flag.data == true && input1_sign && !input2_sign)
        {
            input2_sign = true;
            p2 << odom.pose.pose.position.x, odom.pose.pose.position.y;
        }

        if(input1_sign && input2_sign && !log_flag)
        {

            yaw = atan2((p2 - p1).y(), (p2 - p1).x());
            std::cout << "(p2 - p1).x() " << (p2 - p1).x()  << std::endl;
            std::cout << "(p2 - p1).y() " << (p2 - p1).y()  << std::endl;
            yaw = yaw * 180 / M_PI;
            // yaw = 90.0 - yaw;
            std::cout << "Yaw " << yaw << std::endl;
            ROS_INFO("\033[1;32m[YAW] The Yaw is : %f\033[0m", yaw);
            log_flag = true;
        }
        rate.sleep();
        ros::spinOnce();
    }
    return 0;
}
