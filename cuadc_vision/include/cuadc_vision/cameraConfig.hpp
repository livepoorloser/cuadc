// #pragma once

// #include <ros/ros.h>
// #include <vector>
// #include <string>
// #include <Eigen/Eigen>

// namespace CUADC{

// class CameraConfig
// {
// public:
//     struct CameraParamters
//     {
//         double fx, fy, cx, cy, k_depth_scaling_factor;
//         int width, height;
//         Eigen::Matrix4d T_bc;
//         Eigen::Vector3d t_b1c, t_b2c;
//         std::string Depth_Subscribe_Topic, RGB_Subscribe_Topic;
//         bool use_Synchronizer;
//     };
    
//     struct VehiclePose
//     {
//         bool useOdom, usePose;
//         std::string subscribe_Odometry_topic;
//         std::string subscribe_Pose;
//     };

//     struct Filter
//     {
//         int half_patch_size;
//         double ellipse_high_counter_rate;
//         double filter_height;
//         bool choose_flag;

//         double ellipse_tolerance;
//         double ellipse_min_size, ellipse_max_size;
//         double global_min_cluster_size;
//         double global_max_cluster_size;
//         double global_cluster_tolerance;

//         double area_error_threshold;
//     };

//     std::vector<double> T;
//     std::vector<double> t_b1, t_b2;
//     CameraParamters camera;
//     Filter filter;
//     VehiclePose vehicle_pose;
//     void getParamters(const ros::NodeHandle &nh);
// private:
//     template <typename TName, typename TVal>
// 	void read_essential_param(const ros::NodeHandle &nh, const TName &name, TVal &val)
// 	{
// 		if (nh.getParam(name, val))
// 		{
// 			// pass
// 		}
// 		else
// 		{
// 			ROS_ERROR_STREAM("Read param: " << name << " failed.");
// 			ROS_BREAK();
// 		}
// 	};
// };

// void CameraConfig::getParamters(const ros::NodeHandle &nh)
// {
//     read_essential_param(nh, "CameraParamters/fx", camera.fx);
//     read_essential_param(nh, "CameraParamters/fy", camera.fy);
//     read_essential_param(nh, "CameraParamters/cx", camera.cx);
//     read_essential_param(nh, "CameraParamters/cy", camera.cy);
//     read_essential_param(nh, "CameraParamters/width", camera.width);
//     read_essential_param(nh, "CameraParamters/height", camera.height);
//     read_essential_param(nh, "CameraParamters/k_depth_scaling_factor", camera.k_depth_scaling_factor);
//     read_essential_param(nh, "CameraParamters/T_bc", T);
//     read_essential_param(nh, "CameraParamters/t_b1c", t_b1);
//     read_essential_param(nh, "CameraParamters/t_b2c", t_b2);
//     read_essential_param(nh, "CameraParamters/Depth_Subscribe_Topic", camera.Depth_Subscribe_Topic);
//     read_essential_param(nh, "CameraParamters/RGB_Subscribe_Topic", camera.RGB_Subscribe_Topic);
//     read_essential_param(nh, "CameraParamters/use_Synchronizer", camera.use_Synchronizer);
    
//     camera.T_bc << T.at(0), T.at(1), T.at(2), T.at(3),
//                    T.at(4), T.at(5), T.at(6), T.at(7),
//                    T.at(8), T.at(9), T.at(10), T.at(11),
//                    T.at(12), T.at(13), T.at(14), T.at(15);
//     camera.t_b1c << t_b1.at(0), t_b1.at(1), t_b1.at(2);
//     camera.t_b2c << t_b2.at(0), t_b2.at(1), t_b2.at(2);

//     read_essential_param(nh, "Filter/half_patch_size", filter.half_patch_size);
//     read_essential_param(nh, "Filter/ellipse_high_counter_rate", filter.ellipse_high_counter_rate);
//     read_essential_param(nh, "Filter/filter_height", filter.filter_height);
//     read_essential_param(nh, "Filter/choose_flag", filter.choose_flag);
//     read_essential_param(nh, "Filter/ellipse_tolerance", filter.ellipse_tolerance);
//     read_essential_param(nh, "Filter/ellipse_min_size", filter.ellipse_min_size);
//     read_essential_param(nh, "Filter/ellipse_max_size", filter.ellipse_max_size);
//     read_essential_param(nh, "Filter/global_min_cluster_size", filter.global_min_cluster_size);
//     read_essential_param(nh, "Filter/global_max_cluster_size", filter.global_max_cluster_size);
//     read_essential_param(nh, "Filter/global_cluster_tolerance", filter.global_cluster_tolerance);
//     read_essential_param(nh, "Filter/area_error_threshold", filter.area_error_threshold);

//     read_essential_param(nh, "VehiclePose/useOdom", vehicle_pose.useOdom);
//     read_essential_param(nh, "VehiclePose/usePose", vehicle_pose.usePose);
//     read_essential_param(nh, "VehiclePose/subscribe_Odometry_topic", vehicle_pose.subscribe_Odometry_topic);
//     read_essential_param(nh, "VehiclePose/subscribe_Pose", vehicle_pose.subscribe_Pose);
// }

// } // namespace CUADC




#pragma once

#include <ros/ros.h>
#include <vector>
#include <string>
#include <Eigen/Eigen>

namespace CUADC{

class CameraConfig
{
public:
    struct CameraParamters
    {
        double fx, fy, cx, cy, k_depth_scaling_factor;
        int width, height;
        Eigen::Matrix4d T_bc;
        Eigen::Vector3d t_b1c, t_b2c;
        std::string Depth_Subscribe_Topic, RGB_Subscribe_Topic;
        bool use_Synchronizer;
    };

    struct VehiclePose
    {
        bool useOdom, usePose;
        std::string subscribe_Odometry_topic;
        std::string subscribe_Pose;
    };

    struct Filter
    {
        int half_patch_size;
        double ellipse_high_counter_rate;
        double filter_height;
        bool choose_flag;

        double ellipse_tolerance;
        double ellipse_min_size, ellipse_max_size;
        double global_min_cluster_size;
        double global_max_cluster_size;
        double global_cluster_tolerance;

        double area_error_threshold;

        // —— 新增：椭圆形状/尺寸先验 ——
        // 椭圆轴比检查改为基于飞机姿态预测：期望比 = |cos(θ)|，θ为光轴与世界+Z夹角
        // axis_ratio_tolerance 是观测轴比与期望轴比的最大允许偏差
        double axis_ratio_tolerance;
        std::vector<double> bucket_diameters; // 三个桶的真实直径，例如 [0.5, 0.7, 0.9]
        double diameter_tolerance;     // 物理直径与最近标称直径的最大允许偏差（米）

        // —— 新增：AAMED 调参暴露 ——
        double aamed_theta_fsa;        // 弧度
        double aamed_length_fsa;
        double aamed_T_val;
    };

    std::vector<double> T;
    std::vector<double> t_b1, t_b2;
    CameraParamters camera;
    Filter filter;
    VehiclePose vehicle_pose;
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
            ROS_WARN_STREAM("Optional param " << name << " not set, using default.");
        }
    };
};

void CameraConfig::getParamters(const ros::NodeHandle &nh)
{
    read_essential_param(nh, "CameraParamters/fx", camera.fx);
    read_essential_param(nh, "CameraParamters/fy", camera.fy);
    read_essential_param(nh, "CameraParamters/cx", camera.cx);
    read_essential_param(nh, "CameraParamters/cy", camera.cy);
    read_essential_param(nh, "CameraParamters/width", camera.width);
    read_essential_param(nh, "CameraParamters/height", camera.height);
    read_essential_param(nh, "CameraParamters/k_depth_scaling_factor", camera.k_depth_scaling_factor);
    read_essential_param(nh, "CameraParamters/T_bc", T);
    read_essential_param(nh, "CameraParamters/t_b1c", t_b1);
    read_essential_param(nh, "CameraParamters/t_b2c", t_b2);
    read_essential_param(nh, "CameraParamters/Depth_Subscribe_Topic", camera.Depth_Subscribe_Topic);
    read_essential_param(nh, "CameraParamters/RGB_Subscribe_Topic", camera.RGB_Subscribe_Topic);
    read_essential_param(nh, "CameraParamters/use_Synchronizer", camera.use_Synchronizer);

    camera.T_bc << T.at(0), T.at(1), T.at(2),  T.at(3),
                   T.at(4), T.at(5), T.at(6),  T.at(7),
                   T.at(8), T.at(9), T.at(10), T.at(11),
                   T.at(12),T.at(13),T.at(14), T.at(15);
    camera.t_b1c << t_b1.at(0), t_b1.at(1), t_b1.at(2);
    camera.t_b2c << t_b2.at(0), t_b2.at(1), t_b2.at(2);

    read_essential_param(nh, "Filter/half_patch_size", filter.half_patch_size);
    read_essential_param(nh, "Filter/ellipse_high_counter_rate", filter.ellipse_high_counter_rate);
    read_essential_param(nh, "Filter/filter_height", filter.filter_height);
    read_essential_param(nh, "Filter/choose_flag", filter.choose_flag);
    read_essential_param(nh, "Filter/ellipse_tolerance", filter.ellipse_tolerance);
    read_essential_param(nh, "Filter/ellipse_min_size", filter.ellipse_min_size);
    read_essential_param(nh, "Filter/ellipse_max_size", filter.ellipse_max_size);
    read_essential_param(nh, "Filter/global_min_cluster_size", filter.global_min_cluster_size);
    read_essential_param(nh, "Filter/global_max_cluster_size", filter.global_max_cluster_size);
    read_essential_param(nh, "Filter/global_cluster_tolerance", filter.global_cluster_tolerance);
    read_essential_param(nh, "Filter/area_error_threshold", filter.area_error_threshold);

    // 新增可选项（带默认值，向后兼容）
    read_optional_param(nh, "Filter/axis_ratio_tolerance", filter.axis_ratio_tolerance, 0.2);
    read_optional_param(nh, "Filter/bucket_diameters", filter.bucket_diameters,
                        std::vector<double>{0.5, 0.7, 0.9});
    read_optional_param(nh, "Filter/diameter_tolerance", filter.diameter_tolerance, 0.15);
    read_optional_param(nh, "Filter/aamed_theta_fsa", filter.aamed_theta_fsa, M_PI / 3.0);
    read_optional_param(nh, "Filter/aamed_length_fsa", filter.aamed_length_fsa, 3.4);
    read_optional_param(nh, "Filter/aamed_T_val", filter.aamed_T_val, 0.77);

    read_essential_param(nh, "VehiclePose/useOdom", vehicle_pose.useOdom);
    read_essential_param(nh, "VehiclePose/usePose", vehicle_pose.usePose);
    read_essential_param(nh, "VehiclePose/subscribe_Odometry_topic", vehicle_pose.subscribe_Odometry_topic);
    read_essential_param(nh, "VehiclePose/subscribe_Pose", vehicle_pose.subscribe_Pose);
}

} // namespace CUADC