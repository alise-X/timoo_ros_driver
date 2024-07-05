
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
        pcl::PointCloud<pcl::PointXYZI> cloud;
        for (const auto& p : points_data->points) {
            pcl::PointXYZI point;
            point.x = p.x;
            point.y = p.y;
            point.z = p.z;
            point.intensity = p.intensity;
            cloud.push_back(point);
        }

        sensor_msgs::PointCloud2 output;
        pcl::toROSMsg(cloud, output);
        output.header.frame_id = "timoo";
        output.header.stamp = ros::Time::now();
        points_pub_.publish(output);
    };

    base::DeviceConfig device_config;
    device_config.cut_angle = 60.0;
    device_config.udp_port = 2368;
    device_config.organize_cloud = false;
    device_config.lidar_type = base::SensorType::TIMOO1550STD;

    TimooDriver timoo_driver;
    timoo_driver.Init(device_config);
    timoo_driver.registerFrameCloudCallBack(PubFunction);
    timoo_driver.Start();
    std::cout << "out" << std::endl;

    ros::spin();

}














