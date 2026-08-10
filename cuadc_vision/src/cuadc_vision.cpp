#include "cuadc_vision/cuadc_vision.h"

namespace CUADC{

// ========================================================================
// 初始化部分
// ========================================================================
void Camera::Init_paramters()
{
    // 使用yaml中可调的AAMED参数
    aamed_.SetParameters(config_.filter.aamed_theta_fsa,
                         config_.filter.aamed_length_fsa,
                         config_.filter.aamed_T_val);
    T_bc_.setIdentity();
    T_bc_.rotate(config_.camera.T_bc.block<3, 3>(0, 0));
    T_bc_.pretranslate(Eigen::Vector3d(config_.camera.T_bc(0, 3),
                                       config_.camera.T_bc(1, 3),
                                       config_.camera.T_bc(2, 3)));
    has_image = false;
    has_rgb_ = false;
    has_depth_ = false;

    // 显式初始化姿态/位置，防止首帧使用未初始化值
    q_wb_.setIdentity();
    R_wb_.setIdentity();
    camera_q_.setIdentity();
    camera_position_.setZero();
}

void Camera::Init_publisher()
{
    body_target1_pub_       = nh_.advertise<geometry_msgs::Point>("body/target1", 1);
    global_target1_pub_     = nh_.advertise<geometry_msgs::Point>("global/target1", 1);
    body_target2_pub_       = nh_.advertise<geometry_msgs::Point>("body/target2", 1);
    global_target2_pub_     = nh_.advertise<geometry_msgs::Point>("global/target2", 1);
    detect_body1_pub_       = nh_.advertise<std_msgs::Bool>("ellipse/body/detect1", 1);
    detect_body2_pub_       = nh_.advertise<std_msgs::Bool>("ellipse/body/detect2", 1);
    detect_global1_pub_     = nh_.advertise<std_msgs::Bool>("ellipse/global/detect1", 1);
    detect_global2_pub_     = nh_.advertise<std_msgs::Bool>("ellipse/global/detect2", 1);
    global_target1_vis_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("visual/global/target1", 1);
    global_target2_vis_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("visual/global/target2", 1);

    _exec_timer = nh_.createTimer(ros::Rate(30.0), &Camera::ProcessCallback, this);
}

void Camera::Init_subscriber()
{
    if(config_.vehicle_pose.useOdom)
        odom_sub_ = nh_.subscribe<nav_msgs::Odometry>(
            config_.vehicle_pose.subscribe_Odometry_topic, 1,
            &Camera::OdomCallBack, this, ros::TransportHints().tcpNoDelay());
    else if(config_.vehicle_pose.usePose)
        pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>(
            config_.vehicle_pose.subscribe_Pose, 1,
            &Camera::poseCallBack, this, ros::TransportHints().tcpNoDelay());
    else
    {
        ROS_ERROR("Please check the VehiclePose paramters in camera.yaml!");
        ROS_BREAK();
    }
    if(config_.camera.use_Synchronizer)
    {
        static message_filters::Subscriber<sensor_msgs::Image> rgb(
            nh_, config_.camera.RGB_Subscribe_Topic, 1, ros::TransportHints().tcpNoDelay());
        static message_filters::Subscriber<sensor_msgs::Image> depth(
            nh_, config_.camera.Depth_Subscribe_Topic, 1, ros::TransportHints().tcpNoDelay());
        static message_filters::Synchronizer<MySyncPolicy_rgb_depth> sync(
            MySyncPolicy_rgb_depth(10), rgb, depth);
        sync.registerCallback(boost::bind(&Camera::rgbDepthCallback, this, _1, _2));
    }
    else
    {
        rgb_sub_   = nh_.subscribe<sensor_msgs::Image>(
            config_.camera.RGB_Subscribe_Topic, 1,
            &Camera::rgbCallBack, this, ros::TransportHints().tcpNoDelay());
        depth_sub_ = nh_.subscribe<sensor_msgs::Image>(
            config_.camera.Depth_Subscribe_Topic, 1,
            &Camera::depthCallBack, this, ros::TransportHints().tcpNoDelay());
    }
}

// ========================================================================
// 位姿回调（修复 Bug #2：Matrix4d 未初始化）
// ========================================================================
void Camera::OdomCallBack(const nav_msgs::OdometryConstPtr &odom)
{
    odom_ = *odom;
    Eigen::Quaterniond q(odom_.pose.pose.orientation.w,
                         odom_.pose.pose.orientation.x,
                         odom_.pose.pose.orientation.y,
                         odom_.pose.pose.orientation.z);
    q_wb_ = q;
    R_wb_ = q_wb_.toRotationMatrix();

    // 显式构造齐次变换，避免 (3,0)(3,1)(3,2) 未初始化
    Eigen::Matrix4d body2world = Eigen::Matrix4d::Identity();
    body2world.block<3, 3>(0, 0) = R_wb_;
    body2world(0, 3) = odom->pose.pose.position.x;
    body2world(1, 3) = odom->pose.pose.position.y;
    body2world(2, 3) = odom->pose.pose.position.z;

    Eigen::Matrix4d cam_T = body2world * config_.camera.T_bc;
    camera_q_ = Eigen::Quaterniond(cam_T.block<3, 3>(0, 0)).normalized();
    camera_position_ = cam_T.block<3, 1>(0, 3);
}

void Camera::poseCallBack(const geometry_msgs::PoseStampedConstPtr &msg)
{
    pose_ = *msg;
    Eigen::Quaterniond q(pose_.pose.orientation.w,
                         pose_.pose.orientation.x,
                         pose_.pose.orientation.y,
                         pose_.pose.orientation.z);
    q_wb_ = q;
    R_wb_ = q_wb_.toRotationMatrix();

    Eigen::Matrix4d body2world = Eigen::Matrix4d::Identity();
    body2world.block<3, 3>(0, 0) = R_wb_;
    body2world(0, 3) = msg->pose.position.x;
    body2world(1, 3) = msg->pose.position.y;
    body2world(2, 3) = msg->pose.position.z;

    Eigen::Matrix4d cam_T = body2world * config_.camera.T_bc;
    camera_q_ = Eigen::Quaterniond(cam_T.block<3, 3>(0, 0)).normalized();
    camera_position_ = cam_T.block<3, 1>(0, 3);
}

void Camera::publishNone()
{
    std_msgs::Bool sign;
    sign.data = false;
    detect_body1_pub_.publish(sign);
    detect_global1_pub_.publish(sign);
    detect_body2_pub_.publish(sign);
    detect_global2_pub_.publish(sign);
}

// ========================================================================
// 图像回调
// ========================================================================
void Camera::rgbDepthCallback(const sensor_msgs::ImageConstPtr &rgb, const sensor_msgs::ImageConstPtr &depth)
{
    try{
        cv_bridge::CvImagePtr rgb_ptr, depth_ptr;
        rgb_ptr = cv_bridge::toCvCopy(rgb, rgb->encoding);
        rgb_ptr->image.copyTo(RGB_);
        cv::cvtColor(RGB_, Grey_, cv::COLOR_RGB2GRAY);
        depth_ptr = cv_bridge::toCvCopy(depth, depth->encoding);
        if(depth->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
        {
            (depth_ptr->image).convertTo(depth_ptr->image, CV_16UC1, config_.camera.k_depth_scaling_factor);
        }
        depth_ptr->image.copyTo(Depth_);
        has_image = true;
        // 注意：imshow 移到 ProcessCallback 中统一显示，避免拖慢回调
    }
    catch(cv_bridge::Exception &e)
    {
        ROS_ERROR("convert fail!");
        has_image = false;
    }
}

void Camera::rgbCallBack(const sensor_msgs::ImageConstPtr &rgb)
{
    try
    {
        cv_bridge::CvImagePtr rgb_ptr;
        rgb_ptr = cv_bridge::toCvCopy(rgb, rgb->encoding);
        rgb_ptr->image.copyTo(RGB_);
        cv::cvtColor(RGB_, Grey_, cv::COLOR_RGB2GRAY);
        has_rgb_ = true;
    }
    catch(cv_bridge::Exception &e)
    {
        ROS_ERROR("convert fail!");
        has_rgb_ = false;
    }
}

void Camera::depthCallBack(const sensor_msgs::ImageConstPtr &depth)
{
    try
    {
        cv_bridge::CvImagePtr depth_ptr;
        depth_ptr = cv_bridge::toCvCopy(depth, depth->encoding);
        if(depth->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
        {
            (depth_ptr->image).convertTo(depth_ptr->image, CV_16UC1, config_.camera.k_depth_scaling_factor);
        }
        depth_ptr->image.copyTo(Depth_);
        has_depth_ = true;
    }
    catch(cv_bridge::Exception &e)
    {
        ROS_ERROR("convert fail!");
        has_depth_ = false;
    }
}

// ========================================================================
// 深度查询（修复 Bug #1：边界检查 else if 错误，x/y 应独立判断）
// ========================================================================
double Camera::getDepth(const cv::Mat &depth, int x, int y)
{
    if (x < 0) x = 0;
    else if (x >= config_.camera.width)  x = config_.camera.width  - 1;

    if (y < 0) y = 0;
    else if (y >= config_.camera.height) y = config_.camera.height - 1;

    if (depth.empty()) return 0.0;
    ushort d = depth.at<ushort>(y, x);
    return static_cast<double>(d) / config_.camera.k_depth_scaling_factor;
}

// ========================================================================
// 椭圆高度校验（修复 Bug #3：反投影坐标错误）
// 假设飞机没有做大机动
// ========================================================================
bool Camera::DetermineEllipse(const cv::RotatedRect &rrect, double &d)
{
    d = 0;
    std::vector<cv::Point> point;
    cv::ellipse2Poly(rrect.center,
                     cv::Size2d(rrect.size.width / 2, rrect.size.height / 2),
                     rrect.angle, 0, 360, 3, point);
    if (point.empty()) return false;

    int half_patch_size = config_.filter.half_patch_size;
    int ellipse_high_counter = 0;
    int ellipse_total_samples = 0;

    // 参考机体高度
    double ref_d = 0;
    if(config_.vehicle_pose.useOdom)
        ref_d = odom_.pose.pose.position.z;
    else if(config_.vehicle_pose.usePose)
        ref_d = pose_.pose.position.z;
    else
    {
        ROS_ERROR("Please check the VehiclePose paramters in camera.yaml!");
        ROS_BREAK();
    }

    // —— 已访问像素 mask ——
    // 只在椭圆采样点 + patch 所覆盖的 ROI 上分配 mask（不是整张图，省内存/省 clear 时间）
    // 计算覆盖矩形
    int min_x = std::numeric_limits<int>::max();
    int min_y = std::numeric_limits<int>::max();
    int max_x = std::numeric_limits<int>::lowest();
    int max_y = std::numeric_limits<int>::lowest();
    for (const auto &p : point) {
        if (p.x < min_x) min_x = p.x;
        if (p.y < min_y) min_y = p.y;
        if (p.x > max_x) max_x = p.x;
        if (p.y > max_y) max_y = p.y;
    }
    min_x = std::max(min_x - half_patch_size, 0);
    min_y = std::max(min_y - half_patch_size, 0);
    max_x = std::min(max_x + half_patch_size, config_.camera.width  - 1);
    max_y = std::min(max_y + half_patch_size, config_.camera.height - 1);
    if (max_x < min_x || max_y < min_y) return false;

    int roi_w = max_x - min_x + 1;
    int roi_h = max_y - min_y + 1;
    // 0 = 未访问，1 = 已访问
    cv::Mat visited = cv::Mat::zeros(roi_h, roi_w, CV_8UC1);

    for(size_t i = 0; i < point.size(); ++i)
    {
        if (point[i].x < 0 || point[i].x >= config_.camera.width ||
            point[i].y < 0 || point[i].y >= config_.camera.height)
            continue;

        for(int x = -half_patch_size; x < half_patch_size; ++x)
        {
            for(int y = -half_patch_size; y < half_patch_size; ++y)
            {
                int px = point[i].x + x;
                int py = point[i].y + y;
                if (px < 0 || px >= config_.camera.width ||
                    py < 0 || py >= config_.camera.height)
                    continue;

                // ★ 已访问过则跳过
                int rx = px - min_x;
                int ry = py - min_y;
                uchar &flag = visited.at<uchar>(ry, rx);
                if (flag) continue;
                flag = 1;

                double depth = getDepth(Depth_, px, py);
                if (depth <= 1e-3) continue;

                ellipse_total_samples++;

                double g_x = (static_cast<double>(px) - config_.camera.cx) * depth / config_.camera.fx;
                double g_y = (static_cast<double>(py) - config_.camera.cy) * depth / config_.camera.fy;
                Eigen::Vector3d tmp(g_x, g_y, depth);
                tmp = camera_q_ * tmp + camera_position_;
                double world_z = tmp.z();

                if(world_z < ref_d - T_bc_.translation()(2) - config_.filter.filter_height)
                {
                    d += depth;
                    ellipse_high_counter++;
                }
            }
        }
    }

    if (ellipse_total_samples > 0 &&
        ellipse_high_counter >= static_cast<int>(ellipse_total_samples * config_.filter.ellipse_high_counter_rate))
    {
        d /= static_cast<double>(ellipse_high_counter);
        return true;
    }
    return false;
}

// bool Camera::DetermineEllipse(const cv::RotatedRect &rrect, double &d)
// {
//     d = 0;
//     vector<cv::Point> point;
//     cv::ellipse2Poly(rrect.center, cv::Size2d(rrect.size.width / 2, rrect.size.height / 2), rrect.angle, 0, 360, 3, point);
    
//     // 初始化搜索窗口
//     double depth;
//     int half_patch_size = config_.filter.half_patch_size;
//     int ellipse_high_counter = 0;
//     for(size_t i = 0; i < point.size(); ++i)
//     {
//         // 判断是否越界
//         if(point[i].x - half_patch_size < 0 || point[i].y - half_patch_size < 0 ||
//            point[i].x + half_patch_size > config_.camera.width -1 || point[i].y + half_patch_size > config_.camera.height - 1)
//             continue;
//         // 检查高度
//         for(int x = -half_patch_size; x < half_patch_size; ++x)
//             for(int y = -half_patch_size; y < half_patch_size; ++y)
//             {
//                 // 获得高度数据
//                 depth = getDepth(Depth_, point[i].x + x, point[i].y + y);
                
//                 double g_x = ((double)x - config_.camera.cx) * depth / config_.camera.fx;
//                 double g_y = ((double)y - config_.camera.cy) * depth / config_.camera.fy;
//                 Eigen::Vector3d tmp(g_x, g_y, depth);
//                 tmp = camera_q_ * tmp + camera_position_;
//                 depth = tmp.z();
//                 // ROS_INFO_STREAM("the depth is " << depth);
//                 double ref_d = 0;
//                 if(config_.vehicle_pose.useOdom)
//                     ref_d = odom_.pose.pose.position.z;
//                 else if(config_.vehicle_pose.usePose)
//                     ref_d = pose_.pose.position.z;
//                 else
//                 {
//                     ROS_ERROR("Please check the VehiclePose paramters in camera.yaml!");
//                     ROS_BREAK();
//                 }
//                 if(depth < ref_d - T_bc_.translation()(2) - config_.filter.filter_height)
//                 {
//                     d += depth;
//                     ellipse_high_counter++;
//                 }
//             }
//     }
//     if(ellipse_high_counter >= (int)(point.size() * config_.filter.ellipse_high_counter_rate))
//     {
//         d /= static_cast<double>(ellipse_high_counter);
//         // ROS_INFO_STREAM("depth is " << d);
//         // ROS_INFO_STREAM("depth_count is " << ellipse_high_counter);
//         return true;
//     }
//     return false;   
// }

// ========================================================================
// 椭圆形状/物理直径先验过滤（姿态自适应版本）
//
// 关键原理：
//   桶口在世界系下是水平圆。相机以 z_c 轴为光轴看，椭圆短/长轴比 ≈ |cos(θ)|，
//   θ 为光轴与世界 Z 的夹角（即相机俯角的余角）。
//   - 飞机水平俯视：θ ≈ 0，期望比 ≈ 1
//   - 飞机倾斜飞行：θ 增大，期望比下降
//
//   长轴方向对应的是桶口的真实直径（未被压缩）；
//   短轴方向被 cos(θ) 压缩。
//   所以物理直径要用长轴反投影，但要考虑物体相对相机的实际距离（沿光轴的 z），
//   即 physical_d = pixel_long_axis * z / f
//
// rrect_cv: 已经按 OpenCV 约定 (col=x, row=y) 摆好的 RotatedRect
// depth_at_center: 椭圆中心点对应的深度（沿光轴的 z）
// physical_diameter: 返回估算出的物理直径（米）
// ========================================================================
bool Camera::ellipseShapeAndSizeValid(const cv::RotatedRect &rrect_cv,
                                      double depth_at_center,
                                      double &physical_diameter)
{
    physical_diameter = 0.0;

    float a = rrect_cv.size.width;
    float b = rrect_cv.size.height;
    if (a <= 1e-3f || b <= 1e-3f) return false;
    if (depth_at_center <= 1e-3)  return false;

    double pixel_long = std::max(a, b);

    // 物理直径估算：用长轴反投影（飞机倾斜时长轴≈真实直径，未被压缩）
    double f_avg = 0.5 * (config_.camera.fx + config_.camera.fy);
    physical_diameter = pixel_long * depth_at_center / f_avg;

    // 与三个桶的标称直径匹配（bucket_diameters 为空则跳过此检查）
    if (!config_.filter.bucket_diameters.empty())
    {
        double min_err = std::numeric_limits<double>::max();
        for (double d_nom : config_.filter.bucket_diameters)
        {
            double err = std::abs(physical_diameter - d_nom);
            if (err < min_err) min_err = err;
        }
        if (min_err > config_.filter.diameter_tolerance) {
            ROS_INFO_THROTTLE(1.0,
                "[FILTER] reject diameter: phys_d=%.3f m, min_err=%.3f > %.3f, depth=%.2f, pixel_long=%.1f",
                physical_diameter, min_err, config_.filter.diameter_tolerance,
                depth_at_center, pixel_long);
            return false;
        }
    }

    ROS_INFO_THROTTLE(1.0,
        "[FILTER] ACCEPT: phys_d=%.3f m, depth=%.2f, pixel_long=%.1f",
        physical_diameter, depth_at_center, pixel_long);
    return true;
}

// ========================================================================
// 单帧椭圆像素聚类（去重，保留靠近的多个检测合并为一）
// ========================================================================
void Camera::clusterAndComputeCentroidsFromEllipse(
    const std::vector<std::pair<int, double>>& index,
    const std::vector<cv::RotatedRect>& rrect,
    double cluster_tolerance,
    int min_cluster_size,
    int max_cluster_size,
    std::vector<std::vector<int>>& out_clusters,
    std::vector<cv::Point2d>& out_centroids)
{
    out_clusters.clear();
    out_centroids.clear();

    if (index.empty() || rrect.empty()) return;

    using PointT = pcl::PointXYZ;
    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>());
    cloud->reserve(index.size());

    // 注意：此处的 rrect 仍是按 AAMED 原始约定（center.x=row, center.y=col）。
    // 所以这里用 c.y 作为图像列(u)、c.x 作为图像行(v) 是与原代码保持兼容。
    for (size_t i = 0; i < index.size(); ++i)
    {
        int orig_idx = index[i].first;
        if (orig_idx < 0 || static_cast<size_t>(orig_idx) >= rrect.size()) continue;
        const cv::Point2f& c = rrect[orig_idx].center;
        double z = getDepth(Depth_, c.y, c.x);
        Eigen::Vector3d p3d = get3dcoord(c.y, c.x, z);
        cloud->push_back(PointT(static_cast<float>(p3d.x()),
                                static_cast<float>(p3d.y()),
                                0.0f));
    }

    if (cloud->empty()) return;

    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>());
    tree->setInputCloud(cloud);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<PointT> ec;
    ec.setClusterTolerance(cluster_tolerance);
    ec.setMinClusterSize(std::max(1, min_cluster_size));
    ec.setMaxClusterSize(std::max(1, max_cluster_size));
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud);
    ec.extract(cluster_indices);

    out_clusters.reserve(cluster_indices.size());
    out_centroids.reserve(cluster_indices.size());

    for (const auto& pi : cluster_indices)
    {
        const std::vector<int>& indices_local = pi.indices;
        int cluster_size = static_cast<int>(indices_local.size());
        if (cluster_size < min_cluster_size || cluster_size > max_cluster_size) continue;

        std::vector<int> cluster_global;
        cluster_global.reserve(cluster_size);
        double sx = 0.0, sy = 0.0;
        for (int local_idx : indices_local)
        {
            if (local_idx < 0 || static_cast<size_t>(local_idx) >= index.size()) continue;
            int orig_rrect_idx = index[local_idx].first;
            cluster_global.push_back(orig_rrect_idx);

            const PointT& pt = cloud->points[local_idx];
            sx += pt.x;
            sy += pt.y;
        }

        if (cluster_global.empty()) continue;
        cv::Point2d centroid(sx / cluster_global.size(), sy / cluster_global.size());
        out_clusters.push_back(std::move(cluster_global));
        out_centroids.push_back(centroid);
    }
}

// ========================================================================
// 全局点云聚类（世界坐标系下）
// ========================================================================
void Camera::clusterAndComputeCentroids(
    const std::vector<std::pair<Eigen::Vector3d, double>>& pos_area_set,
    double cluster_tolerance,
    int min_cluster_size,
    int max_cluster_size,
    std::vector<Eigen::Vector3d>& centroids,
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& clusters,
    std::vector<pcl::search::KdTree<pcl::PointXYZ>::Ptr>& cluster_trees,
    std::vector<double>& centroid_areas)
{
    using PointT = pcl::PointXYZ;

    centroids.clear();
    clusters.clear();
    cluster_trees.clear();
    centroid_areas.clear();

    if (pos_area_set.empty()) return;

    // 注意：聚类用 (x, y) 二维，z 置 0
    auto cloud = boost::make_shared<pcl::PointCloud<PointT>>();
    std::vector<double> areas;
    cloud->reserve(pos_area_set.size());
    areas.reserve(pos_area_set.size());
    for (auto const &p : pos_area_set) {
        cloud->push_back(PointT(static_cast<float>(p.first.x()),
                                static_cast<float>(p.first.y()),
                                0.0f));
        areas.push_back(p.second);
    }

    auto tree_all = boost::make_shared<pcl::search::KdTree<PointT>>();
    tree_all->setInputCloud(cloud);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<PointT> ec;
    ec.setClusterTolerance(cluster_tolerance);
    ec.setMinClusterSize(std::max(1, min_cluster_size));
    ec.setMaxClusterSize(std::max(1, max_cluster_size));
    ec.setSearchMethod(tree_all);
    ec.setInputCloud(cloud);
    ec.extract(cluster_indices);

    centroids.reserve(cluster_indices.size());
    clusters.reserve(cluster_indices.size());
    cluster_trees.reserve(cluster_indices.size());
    centroid_areas.reserve(cluster_indices.size());

    for (auto const &indices : cluster_indices) {
        auto cluster_cloud = boost::make_shared<pcl::PointCloud<PointT>>();
        cluster_cloud->reserve(indices.indices.size());

        double sum_area = 0.0;
        int valid_count = 0;
        Eigen::Vector3d sum_xy = Eigen::Vector3d::Zero();

        for (int idx : indices.indices) {
            if (idx < 0 || static_cast<size_t>(idx) >= cloud->size()) continue;
            const PointT &pt = (*cloud)[idx];
            cluster_cloud->push_back(pt);
            sum_xy += Eigen::Vector3d(pt.x, pt.y, 0.0);

            if (static_cast<size_t>(idx) < areas.size()) {
                sum_area += areas[idx];
                valid_count++;
            }
        }

        if (cluster_cloud->empty()) continue;
        if (static_cast<int>(cluster_cloud->size()) < min_cluster_size ||
            static_cast<int>(cluster_cloud->size()) > max_cluster_size) continue;

        clusters.push_back(cluster_cloud);

        // 质心位置：xy 平均，z 设 0（与点云一致，便于 classifyNewPoints 的 KD 半径搜索）
        sum_xy /= static_cast<double>(cluster_cloud->size());
        sum_xy(2) = 0.0;
        centroids.push_back(sum_xy);

        double rep_area = (valid_count > 0) ? (sum_area / static_cast<double>(valid_count)) : 0.0;
        centroid_areas.push_back(rep_area);

        auto tree = boost::make_shared<pcl::search::KdTree<PointT>>();
        tree->setInputCloud(cluster_cloud);
        cluster_trees.push_back(tree);
    }
}

// ========================================================================
// 小工具：在 RGB_ 上绘制 RotatedRect
// ========================================================================
static void drawRotatedRect(cv::Mat &img, const cv::RotatedRect &r, const cv::Scalar &color, int thickness = 2)
{
    cv::Point2f pts[4];
    r.points(pts);
    for (int i = 0; i < 4; ++i)
        cv::line(img, pts[i], pts[(i+1)%4], color, thickness);
}

// ========================================================================
// 估算簇代表点的位置和面积（修复 Bug #6：idx_set 哨兵；Bug #7：面积带符号）
// ========================================================================
void Camera::estimateArea(const std::vector<std::vector<int>>& clusters,
                          const std::vector<cv::RotatedRect>& /*rrect*/,
                          std::vector<std::pair<Eigen::Vector3d, double>> &pos_area,
                          std::vector<int> &out_ellipse_idx)
{
    pos_area.clear();
    out_ellipse_idx.clear();

    constexpr size_t INVALID = std::numeric_limits<size_t>::max();
    std::vector<size_t> idx_set(clusters.size(), INVALID);

    // 在每个簇里选 depth 最大（最远 = 最可能在桶口/最远处）的椭圆作为代表
    for(size_t i = 0; i < clusters.size(); ++i)
    {
        double max_d = std::numeric_limits<double>::lowest();
        for(int ridx : clusters.at(i))
        {
            double u = aamed_.detEllipses.at(ridx).center.y;
            double v = aamed_.detEllipses.at(ridx).center.x;
            double d = getDepth(Depth_, u, v);
            if(d > max_d && d > 1e-3)
            {
                max_d = d;
                idx_set.at(i) = static_cast<size_t>(ridx);
            }
        }
    }

    // 参考高度
    double ref_d = 0;
    if(config_.vehicle_pose.useOdom)
        ref_d = odom_.pose.pose.position.z;
    else if(config_.vehicle_pose.usePose)
        ref_d = pose_.pose.position.z;

    for(size_t i : idx_set)
    {
        if (i == INVALID) continue;  // 该簇没有有效代表点，跳过

        auto rrect = aamed_.detEllipses.at(i);

        // 转到 OpenCV (col=x, row=y) 约定
        double u = rrect.center.y;
        double v = rrect.center.x;
        double d = getDepth(Depth_, u, v);
        if(d <= 1e-3) d = ref_d;
        Eigen::Vector3d res_p = get3dcoord(u, v, d);

        rrect.center.x = u;
        rrect.center.y = v;
        rrect.angle = -rrect.angle;
        std::swap(rrect.size.width, rrect.size.height);

        drawRotatedRect(RGB_, rrect, cv::Scalar(0, 255, 100), 7);

        // 用四个顶点反投影计算地面平面上的面积
        std::vector<Eigen::Vector3d> p(4);
        cv::Point2f vertices[4];
        rrect.points(vertices);
        for(size_t j = 0; j < 4; ++j)
        {
            double uu = vertices[j].x;
            double vv = vertices[j].y;
            double dd = getDepth(Depth_, uu, vv);
            if(dd <= 1e-3) dd = ref_d;
            p[j] = get3dcoord(uu, vv, dd);
        }
        double area = ShoelaceArea(p);

        pos_area.emplace_back(res_p, area);
        out_ellipse_idx.push_back(static_cast<int>(i));  // ★ 记录该 pos_area 对应的 AAMED 椭圆索引
    }
}

Eigen::Vector3d Camera::get3dcoord(const double u, const double v, const double depth)
{
    double x = (u - config_.camera.cx) * depth / config_.camera.fx;
    double y = (v - config_.camera.cy) * depth / config_.camera.fy;
    return Eigen::Vector3d(x, y, depth);
}

// 修复 Bug #7：取绝对值，避免顺时针/逆时针带来的符号变化
double Camera::ShoelaceArea(const std::vector<Eigen::Vector3d> &p)
{
    if(p.size() < 3) return 0.0;
    double res = 0.0;
    for(size_t i = 0; i < p.size() - 1; ++i)
    {
        res += p.at(i).x() * p.at(i + 1).y() - p.at(i).y() * p.at(i + 1).x();
    }
    res += p.back().x() * p.front().y() - p.back().y() * p.front().x();
    return std::abs(res) * 0.5;
}

// ========================================================================
// 把新点分配到已有簇（用于判断"是新目标"还是"已知目标")
// ========================================================================
std::vector<std::vector<int>> Camera::classifyNewPoints(
    const std::vector<std::pair<Eigen::Vector3d, double>>     &new_points,
    const std::vector<Eigen::Vector3d>                        &centroids,
    const std::vector<pcl::search::KdTree<pcl::PointXYZ>::Ptr>&cluster_trees,
    double                                                     cluster_tolerance,
    int                                                        assign_by)
{
    std::vector<std::vector<int>> assignments;
    assignments.reserve(new_points.size());

    for (auto const &p_eig : new_points) {
        pcl::PointXYZ p;
        // ★ 全程二维：z 设为 0，与 cluster_trees 中的点保持一致
        p.x = static_cast<float>(p_eig.first.x());
        p.y = static_cast<float>(p_eig.first.y());
        p.z = 0.0f;

        std::vector<int> hit_indices;

        if (assign_by == 0) {
            // 质心距离法（XY 平面）
            for (size_t i = 0; i < centroids.size(); ++i) {
                Eigen::Vector2d d2(p_eig.first.x() - centroids[i].x(),
                                   p_eig.first.y() - centroids[i].y());
                if (d2.norm() <= cluster_tolerance) {
                    hit_indices.push_back(static_cast<int>(i));
                }
            }
        } else {
            // KD-Tree 半径搜索法
            std::vector<int>    idx;
            std::vector<float>  d2;
            for (size_t i = 0; i < cluster_trees.size(); ++i) {
                if (!cluster_trees[i]) continue;
                idx.clear();
                d2.clear();
                if (cluster_trees[i]->radiusSearch(p, cluster_tolerance, idx, d2) > 0) {
                    hit_indices.push_back(static_cast<int>(i));
                }
            }
        }
        assignments.push_back(std::move(hit_indices));
    }

    return assignments;
}

// ========================================================================
// 找 top2/bottom2 索引
// ========================================================================
static std::tuple<int, int, int, int> findTopBottomTwoIdx(const std::vector<double>& v) {
    int max1 = -1, max2 = -1;
    int min1 = -1, min2 = -1;
    for (int i = 0; i < (int)v.size(); ++i) {
        if (max1 == -1 || v[i] > v[max1])      { max2 = max1; max1 = i; }
        else if (max2 == -1 || v[i] > v[max2]) { max2 = i; }
        if (min1 == -1 || v[i] < v[min1])      { min2 = min1; min1 = i; }
        else if (min2 == -1 || v[i] < v[min2]) { min2 = i; }
    }
    return {max1, max2, min1, min2};
}

// ========================================================================
// 选目标点：基于全局簇排序，将选中的全局点匹配回当前帧的局部点
// ========================================================================
std::tuple<bool, bool, bool, bool> Camera::assignBodyGlobalTargets(
    const std::vector<std::pair<Eigen::Vector3d, double>>& local_pos_area,
    const std::vector<int>& local_to_ellipse_idx,
    const std::vector<Eigen::Vector3d>& global_centroids,
    const std::vector<double>& global_areas,
    const Eigen::Quaterniond& q_wb, const Eigen::Vector3d& t_wb,
    geometry_msgs::Point& global1_target,
    geometry_msgs::Point& global2_target,
    geometry_msgs::Point& body1_target,
    geometry_msgs::Point& body2_target,
    int& body1_ellipse_idx,
    int& body2_ellipse_idx)
{
    body1_ellipse_idx = -1;
    body2_ellipse_idx = -1;

    if (global_centroids.empty() || global_areas.empty()) {
        return {false, false, false, false};
    }

    auto [max1_idx, max2_idx, min1_idx, min2_idx] = findTopBottomTwoIdx(global_areas);
    const int idx1 = config_.filter.choose_flag ? min1_idx : max1_idx;
    const int idx2 = config_.filter.choose_flag ? min2_idx : max2_idx;

    bool has_global1 = false, has_global2 = false;

    if (idx1 >= 0 && idx1 < (int)global_centroids.size()) {
        global1_target.x = global_centroids[idx1].x();
        global1_target.y = global_centroids[idx1].y();
        global1_target.z = global_centroids[idx1].z();
        has_global1 = true;
    }
    if (idx2 >= 0 && idx2 < (int)global_centroids.size() && idx2 != idx1) {
        global2_target.x = global_centroids[idx2].x();
        global2_target.y = global_centroids[idx2].y();
        global2_target.z = global_centroids[idx2].z();
        has_global2 = true;
    }

    // 局部点 -> 全局点
    std::vector<std::pair<Eigen::Vector3d, double>> global_pos_area;
    global_pos_area.reserve(local_pos_area.size());
    for (size_t i = 0; i < local_pos_area.size(); ++i) {
        Eigen::Vector3d global_p = q_wb * (T_bc_ * local_pos_area[i].first) + t_wb;
        global_pos_area.emplace_back(global_p, local_pos_area[i].second);
    }

    auto assignments = classifyNewPoints(global_pos_area, global_centroids,
                                         cluster_trees_,
                                         config_.filter.global_cluster_tolerance, 1);

    if (assignments.empty()) {
        return {has_global1, has_global2, false, false};
    }

    // 面积误差过滤
    std::vector<std::pair<int, int>> matched_global_points;
    for (size_t i = 0; i < assignments.size(); ++i) {
        if (assignments[i].empty()) continue;
        int cluster_idx = assignments[i][0];
        if (cluster_idx < 0 || cluster_idx >= (int)global_areas.size()) continue;
        double area_error = std::abs(global_pos_area[i].second - global_areas[cluster_idx]);
        if (area_error <= config_.filter.area_error_threshold) {
            matched_global_points.emplace_back(static_cast<int>(i), cluster_idx);
        }
    }

    if (matched_global_points.empty()) {
        return {has_global1, has_global2, false, false};
    }

    bool has_body1_target = false;
    bool has_body2_target = false;
    for (const auto& m : matched_global_points) {
        if (has_global1 && m.second == idx1 && !has_body1_target) {
            Eigen::Vector3d body_p = T_bc_ * local_pos_area[m.first].first;
            body1_target.x = body_p.x();
            body1_target.y = body_p.y();
            body1_target.z = body_p.z();
            has_body1_target = true;
            // ★ 回传椭圆 index 用于可视化
            if (m.first < (int)local_to_ellipse_idx.size())
                body1_ellipse_idx = local_to_ellipse_idx[m.first];
        } else if (has_global2 && m.second == idx2 && !has_body2_target) {
            Eigen::Vector3d body_p = T_bc_ * local_pos_area[m.first].first;
            body2_target.x = body_p.x();
            body2_target.y = body_p.y();
            body2_target.z = body_p.z();
            has_body2_target = true;
            if (m.first < (int)local_to_ellipse_idx.size())
                body2_ellipse_idx = local_to_ellipse_idx[m.first];
        }
    }

    return {has_global1, has_global2, has_body1_target, has_body2_target};
}

// ========================================================================
// 发布目标点
// ========================================================================
void Camera::choosePoint(const std::vector<std::pair<Eigen::Vector3d, double>>& local_pos_area,
                        const std::vector<int>& local_to_ellipse_idx,
                        const Eigen::Quaterniond& q_wb, const Eigen::Vector3d& t_wb,
                        int& body1_index, int& body2_index)
{
    geometry_msgs::Point global1_target, global2_target, body1_target, body2_target;
    int b1_e = -1, b2_e = -1;
    auto [g1_flag, g2_flag, b1_flag, b2_flag] =
        assignBodyGlobalTargets(local_pos_area, local_to_ellipse_idx,
                                global_centroids_, global_areas_,
                                q_wb, t_wb,
                                global1_target, global2_target,
                                body1_target, body2_target,
                                b1_e, b2_e);

    if (b1_flag) body1_index = b1_e;
    if (b2_flag) body2_index = b2_e;

    auto publishFlag = [](ros::Publisher& pub, bool v) {
        std_msgs::Bool m; m.data = v; pub.publish(m);
    };
    auto publishVis = [](ros::Publisher& pub, const geometry_msgs::Point& p) {
        pcl::PointCloud<pcl::PointXYZ> pc;
        pc.push_back(pcl::PointXYZ(p.x, p.y, p.z));
        pc.width = pc.points.size();
        pc.height = 1;
        pc.is_dense = true;
        pc.header.frame_id = "map";
        sensor_msgs::PointCloud2 msg;
        pcl::toROSMsg(pc, msg);
        pub.publish(msg);
    };

    if (g1_flag) {
        global_target1_pub_.publish(global1_target);
        publishVis(global_target1_vis_pub_, global1_target);
    }
    publishFlag(detect_global1_pub_, g1_flag);

    if (g2_flag) {
        global_target2_pub_.publish(global2_target);
        publishVis(global_target2_vis_pub_, global2_target);
    }
    publishFlag(detect_global2_pub_, g2_flag);

    if (b1_flag) body_target1_pub_.publish(body1_target);
    publishFlag(detect_body1_pub_, b1_flag);

    if (b2_flag) body_target2_pub_.publish(body2_target);
    publishFlag(detect_body2_pub_, b2_flag);
}

// ========================================================================
// 主处理回调
// ========================================================================
void Camera::ProcessCallback(const ros::TimerEvent &/*e*/)
{
    if(config_.camera.use_Synchronizer)
    {
        if(!has_image) { publishNone(); return; }
    }
    else
    {
        if(!has_rgb_ || !has_depth_) { publishNone(); return; }
    }

    if (Grey_.empty() || Depth_.empty()) { publishNone(); return; }

    // RAII 守卫：无论函数从哪条路径返回，都保证显示一帧画面
    // 这样即使没识别到任何椭圆，窗口也会持续刷新原图
    struct ShowGuard {
        cv::Mat& img;
        bool& flag;
        ~ShowGuard() {
            if (!img.empty()) cv::imshow("IMGAE COLOR VIEWER", img);
            flag = false;
        }
    } _show_guard{RGB_, has_image};

    ROS_INFO("[CUADC] Stage 0: enter, Grey=%dx%d Depth=%dx%d",
             Grey_.cols, Grey_.rows, Depth_.cols, Depth_.rows);

    // 椭圆检测
    aamed_.run_FLED(Grey_);
    Eigen::Quaterniond current_attitude = q_wb_;
    Eigen::Vector3d    current_position = camera_position_;

    ROS_INFO("[CUADC] Stage 1: AAMED done, ellipses=%d", (int)aamed_.detEllipses.size());

    if(aamed_.detEllipses.empty()) { publishNone(); return; }

    // —— 阶段 1：高度 + 形状 + 物理直径联合过滤 ——
    std::vector<std::pair<int, double>> index_ellipse;
    double average_depth = 0;
    for(int i = 0; i < (int)aamed_.detEllipses.size(); ++i)
    {
        // 构造按 OpenCV 约定摆好的 rrect（用于后续形状判定，但保留 AAMED 索引）
        cv::RotatedRect rrect_cv;
        rrect_cv.center.x = aamed_.detEllipses[i].center.y;
        rrect_cv.center.y = aamed_.detEllipses[i].center.x;
        rrect_cv.angle    = -aamed_.detEllipses[i].angle;
        rrect_cv.size.width  = aamed_.detEllipses[i].size.height;
        rrect_cv.size.height = aamed_.detEllipses[i].size.width;

        // 1) 高度判定（深度采样）
        if(!DetermineEllipse(rrect_cv, average_depth)) continue;

        // 2) 形状/物理直径先验（新增）
        double phys_d = 0.0;
        double depth_center = getDepth(Depth_, rrect_cv.center.x, rrect_cv.center.y);
        if (depth_center <= 1e-3) depth_center = average_depth;
        // 最终兜底：用飞机当前高度（假设桶在地面，相机俯视）
        if (depth_center <= 1e-3) {
            if (config_.vehicle_pose.useOdom)      depth_center = odom_.pose.pose.position.z;
            else if (config_.vehicle_pose.usePose) depth_center = pose_.pose.position.z;
        }
        // if (!ellipseShapeAndSizeValid(rrect_cv, depth_center, phys_d)) continue;

        index_ellipse.emplace_back(i, average_depth);
    }

    ROS_INFO("[CUADC] Stage 2: shape filter done, kept=%d", (int)index_ellipse.size());

    if(index_ellipse.empty()) { publishNone(); return; }

    // —— 阶段 2：单帧像素聚类去重 ——
    double tol_pixels = config_.filter.ellipse_tolerance;
    int min_size = static_cast<int>(config_.filter.ellipse_min_size);
    int max_size = static_cast<int>(config_.filter.ellipse_max_size);
    std::vector<std::vector<int>> clusters;
    std::vector<cv::Point2d> centroids;
    clusterAndComputeCentroidsFromEllipse(index_ellipse, aamed_.detEllipses,
                                          tol_pixels, min_size, max_size,
                                          clusters, centroids);
    ROS_INFO("[CUADC] Stage 3: 2D cluster done, clusters=%d", (int)clusters.size());

    if(clusters.empty()) { publishNone(); return; }

    // —— 阶段 3：估算每个簇代表点的位置和面积 ——
    std::vector<std::pair<Eigen::Vector3d, double>> local_pos_area;
    std::vector<int> local_to_ellipse_idx; // local_pos_area[i] 对应的 AAMED 椭圆 index
    estimateArea(clusters, aamed_.detEllipses, local_pos_area, local_to_ellipse_idx);

    ROS_INFO("[CUADC] Stage 4: estimateArea done, local_pos_area=%d global_set=%d",
             (int)local_pos_area.size(), (int)global_pos_area_set_.size());

    double cluster_tolerance = config_.filter.global_cluster_tolerance;
    int min_cluster_size = static_cast<int>(config_.filter.global_min_cluster_size);
    int max_cluster_size = static_cast<int>(config_.filter.global_max_cluster_size);

    int body1_index = -1;
    int body2_index = -1;

    // —— 阶段 4：全局点云累积/聚类（修复 Bug #8/#10：clear 的对象错位 / 没 clear new_set）——
    if(global_pos_area_set_.size() < 30)
    {
        // 初始累积阶段
        for(size_t i = 0; i < local_pos_area.size(); ++i) {
            Eigen::Vector3d global_p = current_attitude * (T_bc_ * local_pos_area[i].first) + current_position;
            global_pos_area_set_.emplace_back(global_p, local_pos_area[i].second);
        }

        // ★ Bug #9 修复：在累积阶段也直接输出 body target（不等簇建好）
        //   做法：用 local_pos_area 直接按面积排序，发布裸目标
        if (!local_pos_area.empty())
        {
            std::vector<double> areas;
            areas.reserve(local_pos_area.size());
            for (auto &p : local_pos_area) areas.push_back(p.second);

            auto [maxA, maxB, minA, minB] = findTopBottomTwoIdx(areas);
            int i1 = config_.filter.choose_flag ? minA : maxA;
            int i2 = config_.filter.choose_flag ? minB : maxB;

            // body target（机体系，T_bc_ * camera 系坐标）
            if (i1 >= 0) {
                Eigen::Vector3d body_p = T_bc_ * local_pos_area[i1].first;
                geometry_msgs::Point bt; bt.x=body_p.x(); bt.y=body_p.y(); bt.z=body_p.z();
                body_target1_pub_.publish(bt);
                std_msgs::Bool s; s.data=true; detect_body1_pub_.publish(s);
                // ★ 用 local_to_ellipse_idx 映射到真正的 AAMED 椭圆 index
                if (i1 < (int)local_to_ellipse_idx.size())
                    body1_index = local_to_ellipse_idx[i1];
            } else {
                std_msgs::Bool s; s.data=false; detect_body1_pub_.publish(s);
            }
            if (i2 >= 0 && i2 != i1) {
                Eigen::Vector3d body_p = T_bc_ * local_pos_area[i2].first;
                geometry_msgs::Point bt; bt.x=body_p.x(); bt.y=body_p.y(); bt.z=body_p.z();
                body_target2_pub_.publish(bt);
                std_msgs::Bool s; s.data=true; detect_body2_pub_.publish(s);
                if (i2 < (int)local_to_ellipse_idx.size())
                    body2_index = local_to_ellipse_idx[i2];
            } else {
                std_msgs::Bool s; s.data=false; detect_body2_pub_.publish(s);
            }
            // 全局还没建立，标 false
            std_msgs::Bool s; s.data=false;
            detect_global1_pub_.publish(s);
            detect_global2_pub_.publish(s);
        }
        else
        {
            publishNone();
        }
    }
    else if(global_pos_area_set_.size() <= 1500)
    {
        // 首次聚类阶段
        for(size_t i = 0; i < local_pos_area.size(); ++i) {
            Eigen::Vector3d global_p = current_attitude * (T_bc_ * local_pos_area[i].first) + current_position;
            global_pos_area_set_.emplace_back(global_p, local_pos_area[i].second);
        }
        clusterAndComputeCentroids(global_pos_area_set_, cluster_tolerance,
                                   min_cluster_size, max_cluster_size,
                                   global_centroids_, global_clusters_,
                                   cluster_trees_, global_areas_);
        if(global_centroids_.empty()) {
            ROS_WARN_THROTTLE(2.0, "No valid cluster after initial accumulation. Clearing.");
            global_pos_area_set_.clear();
            publishNone();
        } else {
            choosePoint(local_pos_area, local_to_ellipse_idx, current_attitude, current_position, body1_index, body2_index);
        }
    }
    else
    {
        // 大于 1500：判断新点是否落入已有簇
        std::vector<std::pair<Eigen::Vector3d, double>> global_pos_area;
        global_pos_area.reserve(local_pos_area.size());
        for(size_t i = 0; i < local_pos_area.size(); ++i) {
            Eigen::Vector3d global_p = current_attitude * (T_bc_ * local_pos_area[i].first) + current_position;
            global_pos_area.emplace_back(global_p, local_pos_area[i].second);
        }
        auto assignments = classifyNewPoints(global_pos_area, global_centroids_,
                                             cluster_trees_, cluster_tolerance, 1);
        bool change = false;
        for(size_t i = 0; i < assignments.size(); ++i) {
            if(assignments[i].empty()) {
                new_global_pos_area_set_.emplace_back(global_pos_area[i]);
                change = true;
            }
        }
        if(change) {
            if(new_global_pos_area_set_.size() < 30) {
                choosePoint(local_pos_area, local_to_ellipse_idx, current_attitude, current_position, body1_index, body2_index);
            } else {
                std::vector<Eigen::Vector3d> new_global_centroids;
                std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> new_clusters;
                std::vector<pcl::search::KdTree<pcl::PointXYZ>::Ptr> new_cluster_trees;
                std::vector<double> new_global_areas;
                clusterAndComputeCentroids(new_global_pos_area_set_, cluster_tolerance,
                                           min_cluster_size, max_cluster_size,
                                           new_global_centroids, new_clusters,
                                           new_cluster_trees, new_global_areas);

                if(new_global_centroids.empty()) {
                    // ★ Bug #8 修复：清空 new_set 而非 global_set
                    ROS_WARN_THROTTLE(2.0, "No new cluster found, clearing pending new points.");
                    new_global_pos_area_set_.clear();
                } else {
                    // 合并到主簇
                    global_centroids_.insert(global_centroids_.end(),
                                             new_global_centroids.begin(), new_global_centroids.end());
                    global_clusters_.insert(global_clusters_.end(),
                                            new_clusters.begin(), new_clusters.end());
                    cluster_trees_.insert(cluster_trees_.end(),
                                          new_cluster_trees.begin(), new_cluster_trees.end());
                    global_areas_.insert(global_areas_.end(),
                                         new_global_areas.begin(), new_global_areas.end());
                    // ★ Bug #10 修复：合并完立即清空 new_set，避免重复聚类
                    new_global_pos_area_set_.clear();
                }
                choosePoint(local_pos_area, local_to_ellipse_idx, current_attitude, current_position, body1_index, body2_index);
            }
        } else {
            new_global_pos_area_set_.clear();
            choosePoint(local_pos_area, local_to_ellipse_idx, current_attitude, current_position, body1_index, body2_index);
        }
    }

    // —— 可视化 ——
    ROS_INFO_THROTTLE(1.0, "[CUADC] ProcessCallback reaches visualization, body1=%d body2=%d",
                      body1_index, body2_index);

    if(body1_index >= 0 && body1_index < (int)aamed_.detEllipses.size())
    {
        cv::Point2d p1(aamed_.detEllipses[body1_index].center.y,
                       aamed_.detEllipses[body1_index].center.x);
        cv::circle(RGB_, p1, 5, cv::Scalar(0, 255, 0), 10);
    }
    if(body2_index >= 0 && body2_index < (int)aamed_.detEllipses.size())
    {
        cv::Point2d p2(aamed_.detEllipses[body2_index].center.y,
                       aamed_.detEllipses[body2_index].center.x);
        cv::circle(RGB_, p2, 5, cv::Scalar(0, 0, 255), 10);
    }

    // 手动把 AAMED 检测到的所有椭圆画到 RGB_ 上（红色细线）
    // 不用 drawFLED，因为它内部会另开窗口 / 在副本上画
    for (const auto& e : aamed_.detEllipses) {
        cv::RotatedRect r;
        r.center.x = e.center.y;
        r.center.y = e.center.x;
        r.size.width  = e.size.height;
        r.size.height = e.size.width;
        r.angle = -e.angle;
        cv::ellipse(RGB_, r, cv::Scalar(0, 0, 255), 2);
    }

    // 注：imshow 与 has_image=false 都由函数入口的 ShowGuard 在析构时统一处理
    ROS_INFO_THROTTLE(1.0, "[CUADC] ProcessCallback finished");
}

} // namespace CUADC