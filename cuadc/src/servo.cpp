#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <iostream>
#include <string>
#include <boost/asio.hpp>

using namespace boost::asio;
using namespace std;

// 全局变量
io_service io;
bool servo1_active = false;
bool servo2_active = false;
ros::Time servo1_start_time;
ros::Time servo2_start_time;

void servo1Callback(const std_msgs::Bool::ConstPtr &msg)
{
    // 只有在收到true且舵机不活跃时才触发
    if (msg->data && !servo1_active) {
        servo1_active = true;
        servo1_start_time = ros::Time::now();
        ROS_INFO("Servo 1 triggered");
    }
}

void servo2Callback(const std_msgs::Bool::ConstPtr &msg)
{
    if (msg->data && !servo2_active) {
        servo2_active = true;
        servo2_start_time = ros::Time::now();
        ROS_INFO("Servo 2 triggered");
    }
}

int main(int argc, char **argv) 
{
    ros::init(argc, argv, "servo_control");
    ros::NodeHandle nh;
    
    // 使用正确的命名空间话题
    ros::Subscriber servo1_sub = nh.subscribe<std_msgs::Bool>("ServoControl1", 10, servo1Callback);
    ros::Subscriber servo2_sub = nh.subscribe<std_msgs::Bool>("ServoControl2", 10, servo2Callback); 
    
    try {
        // 打开串口
        serial_port port(io, "/dev/arduino"); 
        
        // 配置串口参数
        port.set_option(serial_port_base::baud_rate(9600));
        port.set_option(serial_port_base::character_size(8));
        port.set_option(serial_port_base::stop_bits(serial_port_base::stop_bits::one));
        port.set_option(serial_port_base::parity(serial_port_base::parity::none));
        port.set_option(serial_port_base::flow_control(serial_port_base::flow_control::none));
        
        ROS_INFO("Servo control node ready. Waiting for commands...");
        
        string data1 = "1";
        string data2 = "2";
        
        ros::Rate rate(10); // 10Hz循环
        
        while(ros::ok())
        {
            // 检查舵机1是否需要触发
            if(servo1_active)
            {
                ROS_INFO("Sending '1' to Arduino");
                write(port, buffer(data1));
                servo1_active = false; // 立即重置状态，防止重复发送
            }

            // 检查舵机2是否需要触发
            if(servo2_active)
            {
                ROS_INFO("Sending '2' to Arduino");
                write(port, buffer(data2));
                servo2_active = false; // 立即重置状态
            }
            
            ros::spinOnce();
            rate.sleep();
        }   
        
        // 关闭串口
        port.close();
    } 
    catch (const exception& e) {
        ROS_ERROR("Error: %s", e.what());
        return 1;
    }
    return 0;
}
