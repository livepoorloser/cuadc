// #pragma once

// #include <ros/ros.h>

// #include <deque>
// #include <numeric>
// #include <limits>
// #include <utility>
// #include <algorithm>
// #include <limits>

// // 多消息同步回调
// #include <message_filters/subscriber.h>
// #include <message_filters/time_synchronizer.h>
// #include <message_filters/sync_policies/exact_time.h>

// #include <sensor_msgs/image_encodings.h>
// #include <sensor_msgs/CameraInfo.h>
// #include <sensor_msgs/Image.h>
// #include <sensor_msgs/PointCloud2.h>
// #include <cv_bridge/cv_bridge.h>
// #include <image_transport/image_transport.h>
// #include <sensor_msgs/CompressedImage.h>
// #include <sensor_msgs/Image.h>

// #include <nav_msgs/Odometry.h>
// #include <geometry_msgs/Point.h>
// #include <geometry_msgs/PointStamped.h>
// #include <geometry_msgs/PoseStamped.h>
// #include <std_msgs/Bool.h>

// #include <pcl/point_cloud.h>
// #include <pcl/point_types.h>
// #include <pcl_conversions/pcl_conversions.h>
// #include <pcl/io/pcd_io.h>
// #include <pcl/filters/voxel_grid.h>
// #include <pcl/segmentation/extract_clusters.h>
// #include <pcl/search/kdtree.h>

// #include <opencv2/core/core.hpp>
// #include <opencv2/highgui/highgui.hpp>
// #include <opencv2/opencv.hpp>

// #include <Eigen/Eigen>

// #include "AAMED/FLED.h"

// #include "cameraConfig.hpp"

// namespace CUADC{
// struct EllipiseArea
// {
//     int index;
//     double area;
//     double average_depth;
// };

// class Camera
// {
// private:
//     geometry_msgs::Point local_target_point_, global_target_point_;
//     AAMED aamed_;
//     cv::Mat RGB_, Grey_, Depth_;
//     bool has_image;
//     bool has_rgb_;
//     bool has_depth_;

//     ros::NodeHandle nh_;

//     ros::Publisher body_target1_pub_;
//     ros::Publisher global_target1_pub_;
//     ros::Publisher body_target2_pub_;
//     ros::Publisher global_target2_pub_;
//     ros::Publisher detect_body1_pub_;
//     ros::Publisher detect_body2_pub_;
//     ros::Publisher detect_global1_pub_;
//     ros::Publisher detect_global2_pub_;
//     ros::Publisher global_target1_vis_pub_;
//     ros::Publisher global_target2_vis_pub_;

//     ros::Subscriber odom_sub_;
//     ros::Subscriber pose_sub_;
//     ros::Subscriber rgb_sub_;
//     ros::Subscriber depth_sub_;

//     void OdomCallBack(const nav_msgs::OdometryConstPtr &odom);
//     void poseCallBack(const geometry_msgs::PoseStampedConstPtr &msg);
//     void publishNone();
//     void rgbDepthCallback(const sensor_msgs::ImageConstPtr &rgb, const sensor_msgs::ImageConstPtr &depth);
//     void rgbCallBack(const sensor_msgs::ImageConstPtr &rgb);
//     void depthCallBack(const sensor_msgs::ImageConstPtr &depth);
//     void ProcessCallback(const ros::TimerEvent &e);
//     void choosePoint(const std::vector<std::pair<Eigen::Vector3d, double>>& local_pos_area,
//     const Eigen::Quaterniond& q_wb, const Eigen::Vector3d& t_wb, int body1_index, int body2_index);
//     typedef message_filters::sync_policies::ExactTime<sensor_msgs::Image, sensor_msgs::Image> MySyncPolicy_rgb_depth;

//     ros::Timer _exec_timer;

//     Eigen::Isometry3d T_bc_;  // camera坐标系到机体坐标系FLU方向
//     Eigen::Quaterniond q_wb_;  // 飞机姿态
//     Eigen::Matrix3d R_wb_;   // 机体系到世界坐标系
//     Eigen::Quaterniond camera_q_;   // 相机到世界坐标系下的转换   
//     Eigen::Vector3d camera_position_;   // 相机在世界坐标系下的位置
//     nav_msgs::Odometry odom_;   // 里程计数据
//     geometry_msgs::PoseStamped pose_;

//     // 可视化
//     geometry_msgs::PointStamped points_;
    
//     // 参数信息
//     CameraConfig config_;

//     // 存入历史数据用于聚类
//     std::vector<std::pair<Eigen::Vector3d, double>> global_pos_area_set_;  // 存入历史点集（全局坐标系下）
//     std::vector<std::pair<Eigen::Vector3d, double>> new_global_pos_area_set_; // 如果超过最大点数则存入该点集（全局坐标系下），若对该点集进行聚类之后出现新的簇则并入global_centroids_
//     std::vector<Eigen::Vector3d> global_centroids_; // 全局坐标系下的聚类中心点
//     std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> global_clusters_; // 全局坐标系下的聚类点云
//     std::vector<pcl::search::KdTree<pcl::PointXYZ>::Ptr> cluster_trees_; // 全局坐标系下的聚类树
//     std::vector<double> global_areas_; // 每个全局聚类的代表面积（用于稳定排序）

//     void Init_paramters();
//     void Init_publisher();
//     void Init_subscriber();

//     double getDepth(const cv::Mat &depth, int x, int y);
//     bool DetermineEllipse(const cv::RotatedRect &rrect, double &d);
//     std::pair<int, double> filterEllipise_Near(const std::vector<cv::RotatedRect> &detEllipise, const std::vector<std::pair<int, double>> &index);

//     void clusterAndComputeCentroidsFromEllipse(const std::vector<std::pair<int, double>>& index,
//                                                const std::vector<cv::RotatedRect>& rrect,
//                                                double cluster_tolerance,
//                                                int min_cluster_size,
//                                                int max_cluster_size,
//                                                std::vector<std::vector<int>>& out_clusters,
//                                                std::vector<cv::Point2d>& out_centroids);

//     void clusterAndComputeCentroids(
//                 const std::vector<std::pair<Eigen::Vector3d, double>>&       pos_area_set,
//                 double                                                       cluster_tolerance,
//                 int                                                          min_cluster_size,
//                 int                                                          max_cluster_size,
//                 std::vector<Eigen::Vector3d>&                                centroids,
//                 std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>&            clusters,
//                 std::vector<pcl::search::KdTree<pcl::PointXYZ>::Ptr>&        cluster_trees,
//                 std::vector<double>&                                         centroid_areas); // 新增输出：每个簇的代表面积

//     void estimateArea(const std::vector<std::vector<int>>& clusters,
//                       const std::vector<cv::RotatedRect>& rrect,
//                       std::vector<std::pair<Eigen::Vector3d, double>> &pos_area);

//     double ShoelaceArea(const std::vector<Eigen::Vector3d> &p);

//     Eigen::Vector3d get3dcoord(const double u, const double v, const double depth);

//     std::vector<std::vector<int>> classifyNewPoints(
//             const std::vector<std::pair<Eigen::Vector3d, double>>                     &new_points,
//             const std::vector<Eigen::Vector3d>                                        &centroids,
//             const std::vector<pcl::search::KdTree<pcl::PointXYZ>::Ptr>    &cluster_trees,
//             double                                                  cluster_tolerance,
//             int                                                     assign_by);

//     // assignBodyGlobalTargets —— ***已修改实现：基于 global_centroids_（世界系）和 global_areas_ 排序，
//     // 将选中的全局点转换到机体坐标系发布 body/target***
//     std::tuple<bool, bool, bool, bool> assignBodyGlobalTargets(
//     const std::vector<std::pair<Eigen::Vector3d, double>>& pos_area,
//     const std::vector<Eigen::Vector3d>& global_centroids,
//     const std::vector<double>& global_areas,
//     const Eigen::Quaterniond& q_wb, const Eigen::Vector3d& t_wb,
//     geometry_msgs::Point& global1_target, 
//     geometry_msgs::Point& global2_target,
//     geometry_msgs::Point& body1_target, 
//     geometry_msgs::Point& body2_target);
    
// public:
//     Camera(ros::NodeHandle &nh, CameraConfig config, AAMED &aam):nh_(nh), config_(config), aamed_(aam)
//     {
//         // config_.getParamters(nh_);
//         Init_paramters();
//         Init_publisher();
//         Init_subscriber();
//     };
//     ~Camera(){};
// };

// }

#pragma once

#include <ros/ros.h>

#include <deque>
#include <numeric>
#include <limits>
#include <utility>
#include <algorithm>
#include <cmath>

// 多消息同步回调
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/exact_time.h>

#include <sensor_msgs/image_encodings.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <sensor_msgs/CompressedImage.h>

#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/Bool.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>

#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/opencv.hpp>

#include <Eigen/Eigen>

#include "AAMED/FLED.h"

#include "cameraConfig.hpp"

namespace CUADC{

struct EllipiseArea
{
    int index;
    double area;
    double average_depth;
};

class Camera
{
private:
    geometry_msgs::Point local_target_point_, global_target_point_;
    AAMED aamed_;
    cv::Mat RGB_, Grey_, Depth_;
    bool has_image;
    bool has_rgb_;
    bool has_depth_;

    ros::NodeHandle nh_;

    ros::Publisher body_target1_pub_;
    ros::Publisher global_target1_pub_;
    ros::Publisher body_target2_pub_;
    ros::Publisher global_target2_pub_;
    ros::Publisher detect_body1_pub_;
    ros::Publisher detect_body2_pub_;
    ros::Publisher detect_global1_pub_;
    ros::Publisher detect_global2_pub_;
    ros::Publisher global_target1_vis_pub_;
    ros::Publisher global_target2_vis_pub_;

    ros::Subscriber odom_sub_;
    ros::Subscriber pose_sub_;
    ros::Subscriber rgb_sub_;
    ros::Subscriber depth_sub_;

    void OdomCallBack(const nav_msgs::OdometryConstPtr &odom);
    void poseCallBack(const geometry_msgs::PoseStampedConstPtr &msg);
    void publishNone();
    void rgbDepthCallback(const sensor_msgs::ImageConstPtr &rgb, const sensor_msgs::ImageConstPtr &depth);
    void rgbCallBack(const sensor_msgs::ImageConstPtr &rgb);
    void depthCallBack(const sensor_msgs::ImageConstPtr &depth);
    void ProcessCallback(const ros::TimerEvent &e);
    void choosePoint(const std::vector<std::pair<Eigen::Vector3d, double>>& local_pos_area,
                     const std::vector<int>& local_to_ellipse_idx,
                     const Eigen::Quaterniond& q_wb, const Eigen::Vector3d& t_wb,
                     int& body1_index, int& body2_index);
    typedef message_filters::sync_policies::ExactTime<sensor_msgs::Image, sensor_msgs::Image> MySyncPolicy_rgb_depth;

    ros::Timer _exec_timer;

    Eigen::Isometry3d T_bc_;  // camera坐标系到机体坐标系FLU方向
    Eigen::Quaterniond q_wb_;  // 飞机姿态
    Eigen::Matrix3d R_wb_;   // 机体系到世界坐标系
    Eigen::Quaterniond camera_q_;   // 相机到世界坐标系下的转换
    Eigen::Vector3d camera_position_;   // 相机在世界坐标系下的位置
    nav_msgs::Odometry odom_;   // 里程计数据
    geometry_msgs::PoseStamped pose_;

    // 可视化
    geometry_msgs::PointStamped points_;

    // 参数信息
    CameraConfig config_;

    // 存入历史数据用于聚类
    std::vector<std::pair<Eigen::Vector3d, double>> global_pos_area_set_;
    std::vector<std::pair<Eigen::Vector3d, double>> new_global_pos_area_set_;
    std::vector<Eigen::Vector3d> global_centroids_;
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> global_clusters_;
    std::vector<pcl::search::KdTree<pcl::PointXYZ>::Ptr> cluster_trees_;
    std::vector<double> global_areas_;

    void Init_paramters();
    void Init_publisher();
    void Init_subscriber();

    double getDepth(const cv::Mat &depth, int x, int y);
    bool DetermineEllipse(const cv::RotatedRect &rrect, double &d);

    // 椭圆形状先验过滤：长短轴比 + 物理直径与桶标称直径匹配
    bool ellipseShapeAndSizeValid(const cv::RotatedRect &rrect_cv,
                                  double depth_at_center,
                                  double &physical_diameter);

    void clusterAndComputeCentroidsFromEllipse(const std::vector<std::pair<int, double>>& index,
                                               const std::vector<cv::RotatedRect>& rrect,
                                               double cluster_tolerance,
                                               int min_cluster_size,
                                               int max_cluster_size,
                                               std::vector<std::vector<int>>& out_clusters,
                                               std::vector<cv::Point2d>& out_centroids);

    void clusterAndComputeCentroids(
                const std::vector<std::pair<Eigen::Vector3d, double>>&       pos_area_set,
                double                                                       cluster_tolerance,
                int                                                          min_cluster_size,
                int                                                          max_cluster_size,
                std::vector<Eigen::Vector3d>&                                centroids,
                std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>&            clusters,
                std::vector<pcl::search::KdTree<pcl::PointXYZ>::Ptr>&        cluster_trees,
                std::vector<double>&                                         centroid_areas);

    void estimateArea(const std::vector<std::vector<int>>& clusters,
                      const std::vector<cv::RotatedRect>& rrect,
                      std::vector<std::pair<Eigen::Vector3d, double>> &pos_area,
                      std::vector<int> &out_ellipse_idx);

    double ShoelaceArea(const std::vector<Eigen::Vector3d> &p);

    Eigen::Vector3d get3dcoord(const double u, const double v, const double depth);

    std::vector<std::vector<int>> classifyNewPoints(
            const std::vector<std::pair<Eigen::Vector3d, double>>     &new_points,
            const std::vector<Eigen::Vector3d>                        &centroids,
            const std::vector<pcl::search::KdTree<pcl::PointXYZ>::Ptr>&cluster_trees,
            double                                                     cluster_tolerance,
            int                                                        assign_by);

    std::tuple<bool, bool, bool, bool> assignBodyGlobalTargets(
        const std::vector<std::pair<Eigen::Vector3d, double>>& pos_area,
        const std::vector<int>& local_to_ellipse_idx,
        const std::vector<Eigen::Vector3d>& global_centroids,
        const std::vector<double>& global_areas,
        const Eigen::Quaterniond& q_wb, const Eigen::Vector3d& t_wb,
        geometry_msgs::Point& global1_target,
        geometry_msgs::Point& global2_target,
        geometry_msgs::Point& body1_target,
        geometry_msgs::Point& body2_target,
        int& body1_ellipse_idx,
        int& body2_ellipse_idx);

public:
    Camera(ros::NodeHandle &nh, CameraConfig config, AAMED &aam)
        : aamed_(aam), nh_(nh), config_(config)
    {
        Init_paramters();
        Init_publisher();
        Init_subscriber();
    };
    ~Camera(){};
};

} // namespace CUADC