#pragma once 

#include <cstdint>
#include <iostream>
#include <string>

#include "common.h"

namespace timoo {
namespace driver {
namespace base {



struct DeviceConfig
{

    SensorType lidar_type = SensorType::TIMOO16;

    std::string file_name="";
    bool read_fast = false;
    bool read_once = false;
    bool organize_cloud = false;
    bool use_lidar_clock = false;

    float cut_angle = -1; // degree, [0.0, 360.0];  if -1, no cut
    std::string calibration_file = "/home/gongjie/work/driver_tm/src/timoo_add_serizal/timoo_driver/src/timoo/timoo_pointcloud/params/tm16.yaml";

    std::string lidar_ip = "172.168.1.10";
    int udp_port = 2368;
    int status_port = 8603;


    float max_distance = 150.0;
    float min_distance = 0.4;
    float max_angle = 360.0;
    float min_angle = 0.0;
};

} // namespace base
} // namespace driver
} // namespace timoo
