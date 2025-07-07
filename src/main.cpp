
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
    std::cout << "time stamp == " << ros::Time::now()<< std::endl;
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
    std::cout << "time stamp == " << ros::Time::now()<< std::endl;
}

int main(int argc, char **argv) {

    // ROS init
    ros::init(argc, argv, "timoo_ros_driver_node");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");


    ros::Publisher points_pub_ = private_nh.advertise<sensor_msgs::PointCloud2>("/timoo_points", 1);

    // 外部回调函数
    auto PubFunction = [points_pub_](base::TimooPointCloudPtr points_data) {
        std::cout << "pub points num:" << points_data->points.size() << std::endl;
        if (points_data->points.size() > 100000) {
            std::cout << "------------------------------------------" << std::endl;
        }
        std::cout << "timestamp:" << std::to_string(points_data->timestamp) << std::endl;
        #if defined(POINT_TYPE_XYZI)
            pcl::PointCloud<pcl::PointXYZI> cloud;
            AddPointCloud(points_data, cloud,points_pub_);
            std::cout << "POINTXYZI cloud size() === " << cloud.size() <<std::endl;
        #endif

        #if defined(POINT_TYPE_XYZIRT)
            pcl::PointCloud<TimooPointXYZIRT> cloud;
            AddPointCloud(points_data, cloud,points_pub_);
            std::cout << "POINTXYZIRT cloud size() === " << cloud.size() <<std::endl; 
        #endif
    };

    base::DeviceConfig device_config;
    device_config.cut_angle = 60.0;
    device_config.udp_port = 2377;
    device_config.status_port = 8612;
    device_config.organize_cloud = false;
    device_config.lidar_type = base::SensorType::TIMOO16;

    TimooDriver timoo_driver;
    timoo_driver.Init(device_config);
    timoo_driver.registerFrameCloudCallBack(PubFunction);
    timoo_driver.Start();
    std::cout << "out" << std::endl;

    ros::spin();

}














