#include <memory>
#include <string>
#include <thread>
#include <iostream>
#include <cmath>
#include <limits>
#include <type_traits>

// ================= ROS include =================
#ifdef USE_ROS2
  #include <rclcpp/rclcpp.hpp>
  #include <sensor_msgs/msg/point_cloud2.hpp>
  #include <sensor_msgs/msg/laser_scan.hpp>
  #include <sensor_msgs/msg/imu.hpp>
#else
  #include <ros/ros.h>
  #include <sensor_msgs/PointCloud2.h>
  #include <sensor_msgs/LaserScan.h>
  #include <sensor_msgs/Imu.h>
#endif

// ================= Timoo SDK =================
#include "common/common.h"
#include "common/device_config.h"
#include "common/point_type.h"
#include "app/timoo_driver.h"
#include "convert.hpp"
#include "func/advanced_setting.h"

using namespace timoo::driver;

bool remove_invalid_points = false;
bool publish_scan_topic = false;
std::string scan_topic_name = "/scan";
int scan_choosed_ring = 0;
double scan_resolution = 0.007;

#ifdef USE_ROS2
using PointCloud2Msg = sensor_msgs::msg::PointCloud2;
using ImuMsg = sensor_msgs::msg::Imu;
using ScanMsg = sensor_msgs::msg::LaserScan;
#else
using PointCloud2Msg = sensor_msgs::PointCloud2;
using ImuMsg = sensor_msgs::Imu;
using ScanMsg = sensor_msgs::LaserScan;
#endif

template<typename PubT, typename NodeT>
void publish_scan_points(
  const base::TimooPointCloudPtr& points_data,
  PubT& scan_pub,
  NodeT& node)
{
  const float resolution = static_cast<float>(std::abs(scan_resolution));
  if (resolution <= 0.0f) return;

  const size_t scan_size = static_cast<size_t>((2.0 * M_PI) / resolution);
  if (scan_size == 0) return;

  ScanMsg scan_msg;
  scan_msg.header.frame_id = "timoo";
  scan_msg.angle_increment = resolution;
  scan_msg.angle_min = -static_cast<float>(M_PI);
  scan_msg.angle_max = static_cast<float>(M_PI);
  scan_msg.range_min = 0.0f;
  scan_msg.range_max = 200.0f;
  scan_msg.time_increment = 0.0f;
  scan_msg.ranges.assign(scan_size, std::numeric_limits<float>::infinity());
  scan_msg.intensities.assign(scan_size, 0.0f);

  for (const auto& p : points_data->points) {
    if (p.ring_id == scan_choosed_ring) {
      if ((!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) &&
          remove_invalid_points) {
        continue;
      }
      const float range = std::sqrt(p.x * p.x + p.y * p.y);
      const int bin = static_cast<int>((std::atan2(p.y, p.x) + static_cast<float>(M_PI)) / resolution);

      if (bin >= 0 && bin < static_cast<int>(scan_size)) {
        if (range < scan_msg.ranges[bin]) {
          scan_msg.ranges[bin] = range;
          scan_msg.intensities[bin] = p.intensity;
        }
      }
    }
  }

#ifdef USE_ROS2
  scan_msg.header.stamp = node->now();
  scan_pub->publish(scan_msg);
#else
  scan_msg.header.stamp = ros::Time::now();
  scan_pub.publish(scan_msg);
#endif
}

// ================= Publish PointCloud =================
template<typename CloudPubT, typename ScanPubT, typename NodeT>
void PublishPointCloud(
  const base::TimooPointCloudPtr& points_data,
  CloudPubT& pub,
  ScanPubT& scan_pub,
  NodeT& node,
  const std::string& frame_id)
{

  if (publish_scan_topic) {
    publish_scan_points(points_data, scan_pub, node);
  }

  if (points_data->points.size() < 5) return;

  PointCloud2Msg msg;
  timooToROSMsg(points_data->points, msg, frame_id, remove_invalid_points);
  //msg.header.frame_id = frame_id;

#ifdef USE_ROS2
  double sec = points_data->timestamp;
  int64_t nsec = static_cast<int64_t>(sec * 1e9);
  msg.header.stamp = rclcpp::Time(nsec);
  pub->publish(msg);
#else
  msg.header.stamp.fromSec(points_data->timestamp);
  pub.publish(msg);
#endif
}

// ================= Publish IMU =================
template<typename PubT, typename NodeT>
void PublishImu(
  const base::TimooIMUPtr& imu_data,
  PubT& pub,
  NodeT& node,
  const std::string& frame_id)
{
  ImuMsg msg;

#ifdef USE_ROS2
  double sec = imu_data->time;
  int64_t nsec = static_cast<int64_t>(sec * 1e9);
  msg.header.stamp = rclcpp::Time(nsec);
#else
  msg.header.stamp.fromSec(imu_data->time);
#endif
  msg.header.frame_id = frame_id + "_imu";

  msg.linear_acceleration.x = imu_data->Accel_x;
  msg.linear_acceleration.y = imu_data->Accel_y;
  msg.linear_acceleration.z = imu_data->Accel_z;

  msg.angular_velocity.x = imu_data->Gyro_x;
  msg.angular_velocity.y = imu_data->Gyro_y;
  msg.angular_velocity.z = imu_data->Gyro_z;

  msg.orientation.x = imu_data->q1;
  msg.orientation.y = imu_data->q2;
  msg.orientation.z = imu_data->q3;
  msg.orientation.w = imu_data->q0;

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
  std::string frame_id = "timoo";
  double min_distance = 0.5;
  double max_distance = 120.0;
  double distance_resolution = 0.5;
  double min_angle = 0.0;
  double max_angle = 360.0;
  bool organize_cloud = false;
  bool denoise_enable = false;
  std::vector<int> denoise_line = {};
  std::vector<float> denoise_threshold = {1.0, 1.0, 1.0, 1.0};
  std::vector<float> denoise_parameter = {1.0, 1.0, 1.0};
  bool debug_mode = false;
  std::string log_path = "";

#ifdef USE_ROS2

  // ---------- 参数声明 ----------
  node->declare_parameter<bool>("debug_mode", debug_mode);
  node->declare_parameter<std::string>("log_path", log_path);
  node->declare_parameter<bool>("publish_scan_topic", publish_scan_topic);
  node->declare_parameter<std::string>("scan_topic_name", scan_topic_name);
  node->declare_parameter<int>("scan_choosed_ring", scan_choosed_ring);
  node->declare_parameter<double>("scan_resolution", scan_resolution);
  node->declare_parameter<double>("cut_angle", cut_angle);
  node->declare_parameter<int>("udp_port", udp_port);
  node->declare_parameter<int>("status_port", status_port);
  node->declare_parameter<int>("imu_port", imu_port);
  node->declare_parameter<bool>("fixed_points_count", fixed_points_count);
  node->declare_parameter<bool>("remove_invalid_points", remove_invalid_points);
  node->declare_parameter<std::string>("lidar_type", lidar_type);
  node->declare_parameter<std::string>("host_ip", host_ip);
  node->declare_parameter<std::string>("frame_id", frame_id);
  node->declare_parameter<double>("min_distance", min_distance);
  node->declare_parameter<double>("max_distance", max_distance);
  node->declare_parameter<double>("distance_resolution", distance_resolution);
  node->declare_parameter<double>("min_angle",min_angle);
  node->declare_parameter<double>("max_angle",max_angle);
  node->declare_parameter<bool>("use_gps_clock",use_gps_clock);
  node->declare_parameter<bool>("use_tail_time",use_tail_time);
  node->declare_parameter<bool>("use_imu_data",use_imu_data);
  node->declare_parameter<bool>("organize_cloud",organize_cloud);
  node->declare_parameter<bool>("denoise_enable",denoise_enable);

  // 数组类型特殊处理：适配ROS2 Foxy的类型规范
  std::vector<long int> denoise_line_default(denoise_line.begin(), denoise_line.end());
  node->declare_parameter<std::vector<long int>>("denoise_line", denoise_line_default);
  
  std::vector<double> denoise_thd_default(denoise_threshold.begin(), denoise_threshold.end());
  node->declare_parameter<std::vector<double>>("denoise_threshold", denoise_thd_default);

  std::vector<double> denoise_parameter_default(denoise_parameter.begin(), denoise_parameter.end());
  node->declare_parameter<std::vector<double>>("denoise_parameter", denoise_parameter_default);

  // ---------- 参数读取 ----------
  debug_mode = node->get_parameter("debug_mode").as_bool();
  log_path = node->get_parameter("log_path").as_string();
  publish_scan_topic = node->get_parameter("publish_scan_topic").as_bool();
  scan_topic_name = node->get_parameter("scan_topic_name").as_string();
  scan_choosed_ring = node->get_parameter("scan_choosed_ring").as_int();
  scan_resolution = node->get_parameter("scan_resolution").as_double();
  cut_angle = node->get_parameter("cut_angle").as_double();
  udp_port = node->get_parameter("udp_port").as_int();
  status_port = node->get_parameter("status_port").as_int();
  imu_port = node->get_parameter("imu_port").as_int();
  fixed_points_count = node->get_parameter("fixed_points_count").as_bool();
  remove_invalid_points = node->get_parameter("remove_invalid_points").as_bool();
  lidar_type = node->get_parameter("lidar_type").as_string();
  host_ip = node->get_parameter("host_ip").as_string();
  frame_id = node->get_parameter("frame_id").as_string();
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

  // 数组类型转换：long int → int
  auto denoise_line_long = node->get_parameter("denoise_line").as_integer_array();
  denoise_line.clear();
  for (auto v : denoise_line_long) {
    denoise_line.push_back(static_cast<int>(v));
  }

  // 数组类型转换：double → float
  auto denoise_thd_double = node->get_parameter("denoise_threshold").as_double_array();
  denoise_threshold.clear();
  for (auto v : denoise_thd_double) {
    denoise_threshold.push_back(static_cast<float>(v));
  }

  // 数组类型转换：double → float
  auto denoise_parameter_double = node->get_parameter("denoise_parameter").as_double_array();
  denoise_parameter.clear();
  for (auto v : denoise_parameter_double) {
    denoise_parameter.push_back(static_cast<float>(v));
  }



#else
  nh.param("debug_mode", debug_mode, debug_mode);
  nh.param("log_path", log_path, log_path);
  nh.param("publish_scan_topic", publish_scan_topic, publish_scan_topic);
  nh.param("scan_topic_name", scan_topic_name, scan_topic_name);
  nh.param("scan_choosed_ring", scan_choosed_ring, scan_choosed_ring);
  nh.param("scan_resolution", scan_resolution, scan_resolution);
  nh.param("cut_angle", cut_angle, cut_angle);
  nh.param("udp_port", udp_port, udp_port);
  nh.param("status_port", status_port, status_port);
  nh.param("imu_port", imu_port, imu_port);
  nh.param("fixed_points_count", fixed_points_count, fixed_points_count);
  nh.param("remove_invalid_points", remove_invalid_points, remove_invalid_points);
  nh.param("lidar_type", lidar_type, lidar_type);
  nh.param("host_ip", host_ip, host_ip);
  nh.param("frame_id", frame_id, frame_id);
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
  nh.param("denoise_parameter", denoise_parameter, denoise_parameter);

#endif

  // -------- Publisher --------
#ifdef USE_ROS2
  auto cloud_pub = node->create_publisher<PointCloud2Msg>("timoo_points", 10);
  auto scan_pub = node->create_publisher<ScanMsg>(scan_topic_name, 10);
  auto imu_pub   = node->create_publisher<ImuMsg>("imu_data", 10);
#else
  auto cloud_pub = nh.advertise<PointCloud2Msg>("timoo_points", 10);
  auto scan_pub = nh.advertise<ScanMsg>(scan_topic_name, 10);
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
  device_config.debug_mode = debug_mode;
  device_config.log_path = log_path;
  device_config.min_angle = min_angle;
  device_config.max_angle = max_angle;
  device_config.use_gps_clock = use_gps_clock;
  device_config.use_tail_time = use_tail_time;
  device_config.use_imu_data = use_imu_data;
  device_config.organize_cloud = organize_cloud;
  device_config.denoise_enable = denoise_enable;
  device_config.denoise_line = denoise_line;
  device_config.denoise_threshold = denoise_threshold;
  device_config.denoise_parameter = denoise_parameter;

  if (lidar_type == "TIMOO16") device_config.lidar_type = base::SensorType::TIMOO16;
  else if (lidar_type == "TIMOO32") device_config.lidar_type = base::SensorType::TIMOO32;
  else if (lidar_type == "TIMOO1550") device_config.lidar_type = base::SensorType::TIMOO1550;
  else if (lidar_type == "TIMOO1550STD") device_config.lidar_type = base::SensorType::TIMOO1550STD;
  else if (lidar_type == "TIMOO128") device_config.lidar_type = base::SensorType::TIMOO128;
  else if (lidar_type == "TIMOO128V") device_config.lidar_type = base::SensorType::TIMOO128V;
  else if (lidar_type == "TIMOOB32") device_config.lidar_type = base::SensorType::TIMOOB32;
  else if (lidar_type == "TIMOOS1") device_config.lidar_type = base::SensorType::TIMOOS1;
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
  std::cout << "坐标系ID:" << frame_id << std::endl;
  std::cout << "发布扫描话题:" << std::to_string(publish_scan_topic) << std::endl;
  std::cout << "扫描话题名称:" << scan_topic_name << std::endl;
  std::cout << "选择的扫描环:" << scan_choosed_ring << std::endl;
  std::cout << "扫描分辨率:" << scan_resolution << std::endl;
  std::cout << "分帧角度：" << device_config.cut_angle << std::endl;
  std::cout << "雷达数据包端口：" << device_config.udp_port << std::endl;
  std::cout << "雷达设备信息包端口：" << device_config.status_port << std::endl;
  std::cout << "imu端口 : " << device_config.imu_dst_port << std::endl;
  std::cout << "点云矩阵组织：" << std::to_string(device_config.fixed_points_count) << std::endl;
  std::cout << "雷达最小探测距离：" << device_config.min_distance << std::endl;
  std::cout << "雷达最大探测距离：" << device_config.max_distance << std::endl;
  std::cout << "雷达最小分割角度：" << device_config.min_angle << std::endl;
  std::cout << "雷达最大分割角度：" << device_config.max_angle << std::endl;
  std::cout << "距离分辨率: " << device_config.distance_resolution  << std::endl;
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
  std::cout << "点云噪点径向过滤参数： [";
  for (size_t i = 0; i < device_config.denoise_parameter.size(); ++i) {
    std::cout << device_config.denoise_parameter[i] << ", ";
  }
  std::cout << "]" << std::endl;
  std::cout << "调试模式:" << std::to_string(device_config.debug_mode) << std::endl;
  std::cout << "日志路径:" << device_config.log_path << std::endl;

  std::cout << "******************************************************************************************" << std::endl;

  // -------- Driver --------
  TimooDriver driver;
  driver.Init(device_config);

  driver.registerFrameCloudCallBack(
    [&](base::TimooPointCloudPtr cloud_data) {

#ifdef USE_ROS2
      PublishPointCloud(cloud_data, cloud_pub, scan_pub, node, frame_id);
#else
      PublishPointCloud(cloud_data, cloud_pub, scan_pub, nh, frame_id);
#endif
    });

  driver.registerFrameImuCallBack(
    [&](base::TimooIMUPtr imu_data) {
#ifdef USE_ROS2
      PublishImu(imu_data, imu_pub, node, frame_id);
#else
      PublishImu(imu_data, imu_pub, nh, frame_id);
#endif
    });

  driver.Start();


//回波模式切换调用实例
// sleep(5);
// bool setechostatus;
// setechostatus = driver.getAdvFunc()->setEchoMode(3);
// std::cout << "setechostatus: " << echostatus << std::endl;

#ifdef USE_ROS2
  rclcpp::spin(node);
  rclcpp::shutdown();
#else
  ros::spin();
#endif

  return 0;
}
