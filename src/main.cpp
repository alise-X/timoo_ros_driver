#include <memory>
#include <string>
#include <thread>
#include <iostream>
#include <cmath>

// ================= ROS include =================
#ifdef USE_ROS2
  #include <rclcpp/rclcpp.hpp>
  #include <sensor_msgs/msg/point_cloud2.hpp>
  #include <sensor_msgs/msg/imu.hpp>
#else
  #include <ros/ros.h>
  #include <sensor_msgs/PointCloud2.h>
  #include <sensor_msgs/Imu.h>
#endif

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>

// ================= Timoo SDK =================
#include "common/common.h"
#include "common/device_config.h"
#include "common/point_type.h"
#include "app/timoo_driver.h"

using namespace timoo::driver;

bool remove_invalid_points = false;

// ================= Point Type =================
struct TimooPointXYZIRT {
  PCL_ADD_POINT4D;
  float intensity;
  uint16_t ring = 0;
  float time = 0;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
} EIGEN_ALIGN16;

POINT_CLOUD_REGISTER_POINT_STRUCT(
  TimooPointXYZIRT,
  (float, x, x)
  (float, y, y)
  (float, z, z)
  (float, intensity, intensity)
  (uint16_t, ring, ring)
  (float, time, time)
)

#ifdef USE_ROS2
using PointCloud2Msg = sensor_msgs::msg::PointCloud2;
using ImuMsg = sensor_msgs::msg::Imu;
#else
using PointCloud2Msg = sensor_msgs::PointCloud2;
using ImuMsg = sensor_msgs::Imu;
#endif

// ================= Publish PointCloud =================
template<typename PointT, typename PubT, typename NodeT>
void PublishPointCloud(
  const base::TimooPointCloudPtr& points_data,
  pcl::PointCloud<PointT>& cloud,
  PubT& pub,
  NodeT& node)
{
  for (const auto& p : points_data->points) {
    if ((!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) &&
        remove_invalid_points) {
      continue;
    }

    PointT pt;
    pt.x = p.x;
    pt.y = p.y;
    pt.z = p.z;
    pt.intensity = p.intensity;

    if constexpr (std::is_same<PointT, TimooPointXYZIRT>::value) {
      pt.ring = p.ring_id;
      pt.time = p.time;
    }

    cloud.push_back(pt);
  }

  if (!cloud.empty()) {
    std::cout << "[DEBUG] First point: x=" << cloud[0].x
              << ", y=" << cloud[0].y
              << ", z=" << cloud[0].z << std::endl;
  }

  if (cloud.size() < 5) return;

  PointCloud2Msg msg;
  pcl::toROSMsg(cloud, msg);
  msg.header.frame_id = "timoo";

#ifdef USE_ROS2
  msg.header.stamp = node->now();
  pub->publish(msg);
#else
  msg.header.stamp = ros::Time::now();
  pub.publish(msg);
#endif
}

// ================= Publish IMU =================
template<typename PubT, typename NodeT>
void PublishImu(
  const base::TimooIMUPtr& imu_data,
  PubT& pub,
  NodeT& node)
{
  ImuMsg msg;

#ifdef USE_ROS2
  msg.header.stamp = node->now();
#else
  msg.header.stamp = ros::Time::now();
#endif
  msg.header.frame_id = "timoo_imu";

  msg.linear_acceleration.x = imu_data->Accel_x;
  msg.linear_acceleration.y = imu_data->Accel_y;
  msg.linear_acceleration.z = imu_data->Accel_z;

  msg.angular_velocity.x = imu_data->Gyro_x;
  msg.angular_velocity.y = imu_data->Gyro_y;
  msg.angular_velocity.z = imu_data->Gyro_z;

  msg.orientation_covariance[0] = -1;

  msg.linear_acceleration_covariance[0] = 0.01;
  msg.linear_acceleration_covariance[4] = 0.01;
  msg.linear_acceleration_covariance[8] = 0.01;

  msg.angular_velocity_covariance[0] = 0.001;
  msg.angular_velocity_covariance[4] = 0.001;
  msg.angular_velocity_covariance[8] = 0.001;

#ifdef USE_ROS2
  pub->publish(msg);
#else
  pub.publish(msg);
#endif
}

// ================= main =================
int main(int argc, char** argv)
{
#ifdef USE_ROS2
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("timoo_ros_driver_node");
#else
  ros::init(argc, argv, "timoo_ros_driver_node");
  ros::NodeHandle nh;
#endif

  // -------- Parameters --------
  double cut_angle = 180.0;
  int udp_port = 2368;
  int status_port = 8603;
  int imu_port = 65535;
  bool fixed_points_count = false;
  bool use_imu_data = false;
  bool use_gps_clock = false;
  bool use_tail_time =false;
  std::string lidar_type = "TIMOO16";
  std::string host_ip = "192.168.1.106";
  double min_distance = 0.5;
  double max_distance = 120.0;
  double distance_resolution = 0.5;
  double min_angle = 0.0;
  double max_angle = 360.0;
  bool organize_cloud = false;
  bool denoise_enable = false;
  std::vector<int> denoise_line = {};
  std::vector<float> denoise_threshold = {1,0, 1.0, 1.0, 1.0};

#ifdef USE_ROS2
  node->declare_parameter<double>("cut_angle", cut_angle);
  node->declare_parameter<int>("udp_port", udp_port);
  node->declare_parameter<int>("status_port", status_port);
  node->declare_parameter<int>("imu_port", imu_port);
  node->declare_parameter<bool>("fixed_points_count", fixed_points_count);
  node->declare_parameter<bool>("remove_invalid_points", remove_invalid_points);
  node->declare_parameter<std::string>("lidar_type", lidar_type);
  node->declare_parameter<std::string>("host_ip", host_ip);
  node->declare_parameter<double>("min_distance", min_distance);
  node->declare_parameter<double>("max_distance", max_distance);
  node->declare_parameter<double>("distance_resolution", distance_resolution);
  node->declare_parameter<double>("min_angle",min_angle);
  node->declare_parameter<double>("max_angle",max_angle);
  node->declare_parameter<bool>("use_gps_clock",use_gps_clock);
  node->declare_parameter<bool>("use_tail_time",use_tail_time);
  node->declare_parameter<bool>("use_imu_data",use_imu_data);
  node->declare_parameter<bool>("organize_cloud",organize_cloud);
  node->declare_parameter<bool>("denoise_enable",organize_cloud);


  cut_angle = node->get_parameter("cut_angle").as_double();
  udp_port = node->get_parameter("udp_port").as_int();
  status_port = node->get_parameter("status_port").as_int();
  imu_port = node->get_parameter("imu_port").as_int();
  fixed_points_count = node->get_parameter("fixed_points_count").as_bool();
  remove_invalid_points = node->get_parameter("remove_invalid_points").as_bool();
  lidar_type = node->get_parameter("lidar_type").as_string();
  host_ip = node->get_parameter("host_ip").as_string();
  min_distance = node->get_parameter("min_distance").as_double();
  max_distance = node->get_parameter("max_distance").as_double();
  distance_resolution = node->get_parameter("distance_resolution").as_double();
  min_angle = node->get_parameter("min_angle").as_double();
  max_angle = node->get_parameter("max_angle").as_double();
  use_gps_clock = node->get_parameter("use_gps_clock").as_bool();
  use_tail_time = node->get_parameter("use_tail_time").as_bool();
  use_imu_data = node->get_parameter("use_imu_data").as_bool();
  organize_cloud = node->get_parameter("organize_cloud").as_bool();
  denoise_enable = node->get_parameter("denoise_enable").as_bool();


#else
  nh.param("cut_angle", cut_angle, cut_angle);
  nh.param("udp_port", udp_port, udp_port);
  nh.param("status_port", status_port, status_port);
  nh.param("imu_port", imu_port, imu_port);
  nh.param("fixed_points_count", fixed_points_count, fixed_points_count);
  nh.param("remove_invalid_points", remove_invalid_points, remove_invalid_points);
  nh.param("lidar_type", lidar_type, lidar_type);
  nh.param("host_ip", host_ip, host_ip);
  nh.param("min_distance", min_distance, min_distance);
  nh.param("max_distance", max_distance, max_distance);
  nh.param("distance_resolution", distance_resolution, distance_resolution);
  nh.param("min_angle", min_angle, min_angle);
  nh.param("max_angle", max_angle, max_angle);
  nh.param("use_gps_clock", use_gps_clock, use_gps_clock);
  nh.param("use_tail_time", use_tail_time, use_tail_time);
  nh.param("use_imu_data", use_imu_data, use_imu_data);
  nh.param("organize_cloud", organize_cloud, organize_cloud);
  nh.param("denoise_enable", denoise_enable, denoise_enable);
  nh.param("denoise_line", denoise_line, denoise_line);
  nh.param("denoise_threshold", denoise_threshold, denoise_threshold);

#endif

  // -------- Publisher --------
#ifdef USE_ROS2
  auto cloud_pub = node->create_publisher<PointCloud2Msg>("timoo_points", 10);
  auto imu_pub   = node->create_publisher<ImuMsg>("imu_data", 10);
#else
  auto cloud_pub = nh.advertise<PointCloud2Msg>("timoo_points", 10);
  auto imu_pub   = nh.advertise<ImuMsg>("imu_data", 10);
#endif

  // -------- Device config --------
  base::DeviceConfig device_config;
  device_config.cut_angle = cut_angle;
  device_config.udp_port = udp_port;
  device_config.status_port = status_port;
  device_config.fixed_points_count = fixed_points_count;
  device_config.min_distance = min_distance;
  device_config.max_distance = max_distance;
  device_config.imu_dst_port = imu_port;
  device_config.host_ip = host_ip;
  device_config.distance_resolution = distance_resolution;
  device_config.min_angle = min_angle;
  device_config.max_angle = max_angle;
  device_config.use_gps_clock = use_gps_clock;
  device_config.use_tail_time = use_tail_time;
  device_config.use_imu_data = use_imu_data;
  device_config.organize_cloud = organize_cloud;
  device_config.denoise_enable = denoise_enable;
  device_config.denoise_line = denoise_line;
  device_config.denoise_threshold = denoise_threshold;

  if (lidar_type == "TIMOO16") device_config.lidar_type = base::SensorType::TIMOO16;
  else if (lidar_type == "TIMOO32") device_config.lidar_type = base::SensorType::TIMOO32;
  else if (lidar_type == "TIMOO1550") device_config.lidar_type = base::SensorType::TIMOO1550;
  else if (lidar_type == "TIMOO1550STD") device_config.lidar_type = base::SensorType::TIMOO1550STD;
  else if (lidar_type == "TIMOO128") device_config.lidar_type = base::SensorType::TIMOO128;
  else if (lidar_type == "TIMOO128V") device_config.lidar_type = base::SensorType::TIMOO128V;
  else if (lidar_type == "TIMOOB32") device_config.lidar_type = base::SensorType::TIMOOB32;
  else {
    #ifdef USE_ROS2
      RCLCPP_WARN(node->get_logger(), "Unknown lidar_type: %s", lidar_type.c_str());
    #else
      ROS_WARN("Unknown lidar_type: %s", lidar_type.c_str());
    #endif
  }

  std::cout << "********************************雷达参数**********************************************" << std::endl;
    std::cout << "雷达型号：" << lidar_type << std::endl;
    std::cout << "本机ip" << host_ip << std::endl;
    std::cout << "分帧角度：" << device_config.cut_angle << std::endl;
    std::cout << "雷达数据包端口：" << device_config.udp_port << std::endl;
    std::cout << "雷达设备信息包端口：" << device_config.status_port << std::endl;
    std::cout << "imu端口 : " << device_config.imu_dst_port << std::endl;
    std::cout << "点云矩阵组织：" << std::to_string(device_config.fixed_points_count) << std::endl;
    std::cout << "雷达最小探测距离：" << device_config.min_distance << std::endl;
    std::cout << "雷达最大探测距离：" << device_config.max_distance << std::endl;
    std::cout << "雷达最小分割角度：" << device_config.min_angle << std::endl;
    std::cout << "雷达最大分割角度：" << device_config.max_angle << std::endl;
    std::cout << "距离分辨率：" << device_config.distance_resolution << std::endl;
    std::cout << "使用gps时间:" << std::to_string(device_config.use_gps_clock) << std::endl;
    std::cout << "时间戳从尾开始:" << std::to_string(device_config.use_tail_time) << std::endl;
    std::cout << "开启Imu:" << std::to_string(device_config.use_imu_data) << std::endl;
    std::cout << "点云按通道排序：" << std::to_string(device_config.organize_cloud) << std::endl;
    std::cout << "过滤点云nan值:" << remove_invalid_points << std::endl;
    std::cout << "点云噪点过滤:" << denoise_enable << std::endl;
    std::cout << "点云噪点过滤线数： [";
    for (size_t i = 0; i < device_config.denoise_line.size(); ++i) {
      std::cout << device_config.denoise_line[i] << ", ";
    }
    std::cout << "]" << std::endl;
    std::cout << "点云噪点过滤参数阈值： [";
    for (size_t i = 0; i < device_config.denoise_threshold.size(); ++i) {
      std::cout << device_config.denoise_threshold[i] << ", ";
    }
    std::cout << "]" << std::endl;

  std::cout << "******************************************************************************************" << std::endl;

  // -------- Driver --------
  TimooDriver driver;
  driver.Init(device_config);

  driver.registerFrameCloudCallBack(
    [&](base::TimooPointCloudPtr cloud_data) {
#if defined(POINT_TYPE_XYZI)
      pcl::PointCloud<pcl::PointXYZI> cloud;
#elif defined(POINT_TYPE_XYZIRT)
      pcl::PointCloud<TimooPointXYZIRT> cloud;
#endif
#ifdef USE_ROS2
      PublishPointCloud(cloud_data, cloud, cloud_pub, node);
#else
      PublishPointCloud(cloud_data, cloud, cloud_pub, nh);
#endif
    });

  driver.registerFrameImuCallBack(
    [&](base::TimooIMUPtr imu_data) {
#ifdef USE_ROS2
      PublishImu(imu_data, imu_pub, node);
#else
      PublishImu(imu_data, imu_pub, nh);
#endif
    });

  driver.Start();

#ifdef USE_ROS2
  rclcpp::spin(node);
  rclcpp::shutdown();
#else
  ros::spin();
#endif

  return 0;
}
