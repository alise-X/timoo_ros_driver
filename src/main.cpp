
// #include "pcl/impl/point_types.hpp"
#include <memory>
#include <ros/ros.h>

#include <sensor_msgs/PointCloud2.h>

#include <pcl_conversions/pcl_conversions.h>
  
#include <pcl/io/pcd_io.h> 
#include <string>
#include <thread>

#include "common/common.h"
#include "common/device_config.h"
#include "common/point_type.h"
#include "app/timoo_driver.h"
#include "ros/init.h"
#include <sensor_msgs/Imu.h>

using namespace timoo::driver;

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
 typedef pcl::PointCloud<TimooPointXYZIRT> TimooPointCloudXYZIRT;

void AddPointCloud(const base::TimooPointCloudPtr& points_data,
                   pcl::PointCloud<TimooPointXYZIRT>& cloud,ros::Publisher points_pub_) {
  for (const auto& p : points_data->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }

    TimooPointXYZIRT point;
    point.x = p.x;
    point.y = p.y;
    point.z = p.z;
    point.intensity = p.intensity;
    point.ring = p.ring_id;
    point.time = p.time; // Assuming time is not used in this context
    cloud.push_back(point);
  }

    if(cloud.size() < 5){return;}
    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(cloud, output);
    output.header.frame_id = "timoo";
    // output.header.stamp =ros::Time(points_data->timestamp);
    output.header.stamp = ros::Time::now();
    points_pub_.publish(output);
    //std::cout << "time stamp == " << ros::Time::now()<< std::endl;
}

void AddPointCloud(const base::TimooPointCloudPtr& points_data,
                   pcl::PointCloud<pcl::PointXYZI>& cloud, ros::Publisher points_pub_) {
  for (const auto& p : points_data->points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }

    pcl::PointXYZI point;
    point.x = p.x;
    point.y = p.y;
    point.z = p.z;
    point.intensity = p.intensity;
    cloud.push_back(point);
  }

    if(cloud.size() < 5){return;}
    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(cloud, output);
    output.header.frame_id = "timoo";
    // output.header.stamp =ros::Time(points_data->timestamp);
    output.header.stamp = ros::Time::now();
    points_pub_.publish(output);
    //std::cout << "time stamp == " << ros::Time::now()<< std::endl;
}

int main(int argc, char **argv) {

    // ROS init
    ros::init(argc, argv, "timoo_ros_driver_node");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");


    ros::Publisher points_pub_ = private_nh.advertise<sensor_msgs::PointCloud2>("/timoo_points", 1);
    ros::Publisher imu_pub_ = private_nh.advertise<sensor_msgs::Imu>("/imu_data", 10);

    // 外部回调函数
    auto PubFunction = [points_pub_](base::TimooPointCloudPtr points_data) {
        //std::cout << "pub points num:" << points_data->points.size() << std::endl;
        if (points_data->points.size() > 100000) {
            std::cout << "------------------------------------------" << std::endl;
        }
        //std::cout << "timestamp:" << std::to_string(points_data->timestamp) << std::endl;
        #if defined(POINT_TYPE_XYZI)
            pcl::PointCloud<pcl::PointXYZI> cloud;
            AddPointCloud(points_data, cloud,points_pub_);
            //std::cout << "POINTXYZI cloud size() === " << cloud.size() <<std::endl;
        #endif

        #if defined(POINT_TYPE_XYZIRT)
            pcl::PointCloud<TimooPointXYZIRT> cloud;
            AddPointCloud(points_data, cloud,points_pub_);
            //std::cout << "POINTXYZIRT cloud size() === " << cloud.size() <<std::endl; 
        #endif
    };

    auto PubFunction1 = [imu_pub_](base::TimooIMUPtr imu_data) {
        // 从传感器获取数据 - 这里用伪代码表示
        // 实际应用中需要替换为您的实际数据读取代码
        uint32_t time = imu_data->time;
        int16_t Accel_x = imu_data->Accel_x;
        int16_t Accel_y = imu_data->Accel_y;
        int16_t Accel_z = imu_data->Accel_z;
        int16_t Gyro_x = imu_data->Gyro_x;
        int16_t Gyro_y = imu_data->Gyro_y;
        int16_t Gyro_z = imu_data->Gyro_z;
        
        std::cout << "Accel_x == " << Accel_x << std::endl;
        std::cout << "Accel_y == " << Accel_y << std::endl;
        std::cout << "Accel_z == " << Accel_z << std::endl;

        std::cout << "Gyro_x == " << Gyro_x << std::endl;
        std::cout << "Gyro_y == " << Gyro_y << std::endl;
        std::cout << "Gyro_z == " << Gyro_z << std::endl;

        // 创建IMU消息
        sensor_msgs::Imu imu_msg;
        
        // 设置消息头和时间戳
        imu_msg.header.stamp = ros::Time::now(); // 使用ROS当前时间
        imu_msg.header.frame_id = "timoo_lidar"; // 坐标系名称
        
        // 转换原始数据为物理量（根据您的传感器规格调整转换系数）
        // 假设加速度计量程为 ±2g，灵敏度为 16384 LSB/g
        const float accel_scale = 6.0f * 9.8f / 32768.0f; // 转换为 m/s²
        
        // 假设陀螺仪量程为 ±250 dps，灵敏度为 131 LSB/dps
        const float gyro_scale = (M_PI / 180.0f) * 1000.0f / 32768.0f; // 转换为 rad/s
        
        // 转换加速度数据（原始数据为16位有符号整数）
        imu_msg.linear_acceleration.x = static_cast<int16_t>(Accel_x) * accel_scale;
        imu_msg.linear_acceleration.y = static_cast<int16_t>(Accel_y) * accel_scale;
        imu_msg.linear_acceleration.z = static_cast<int16_t>(Accel_z) * accel_scale;
        
        // 转换陀螺仪数据
        imu_msg.angular_velocity.x = static_cast<int16_t>(Gyro_x) * gyro_scale;
        imu_msg.angular_velocity.y = static_cast<int16_t>(Gyro_y) * gyro_scale;
        imu_msg.angular_velocity.z = static_cast<int16_t>(Gyro_z) * gyro_scale;
        
        // 设置协方差矩阵（根据传感器精度调整）
        // 加速度协方差（假设各轴独立，方差为0.01 m²/s⁴）
        imu_msg.linear_acceleration_covariance[0] = 0.01;
        imu_msg.linear_acceleration_covariance[4] = 0.01;
        imu_msg.linear_acceleration_covariance[8] = 0.01;
        
        // 陀螺仪协方差（假设各轴独立，方差为0.0001 rad²/s²）
        imu_msg.angular_velocity_covariance[0] = 0.0001;
        imu_msg.angular_velocity_covariance[4] = 0.0001;
        imu_msg.angular_velocity_covariance[8] = 0.0001;
        
        // 姿态四元数（未提供，设置为0并标记为无效）
        imu_msg.orientation_covariance[0] = -1; // 表示无效姿态
                // 发布消息
        imu_pub_.publish(imu_msg);
          //std::cout << "shoudao imu " << std::endl;
    };

    base::DeviceConfig device_config;
    device_config.cut_angle = 60.0;
    device_config.udp_port = 2368;
    device_config.status_port = 8603;
    device_config.organize_cloud = false;
    device_config.lidar_type = base::SensorType::TIMOO16;
    device_config.imu_src_port=7788;
    device_config.imu_dst_port=7788;

    TimooDriver timoo_driver;
    timoo_driver.Init(device_config);
    timoo_driver.registerFrameCloudCallBack(PubFunction);
    timoo_driver.registerFrameImuCallBack(PubFunction1);
    timoo_driver.Start();
    std::cout << "out" << std::endl;

    ros::spin();

}