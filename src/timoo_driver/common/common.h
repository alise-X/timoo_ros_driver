
#pragma once 

#include <cstdint>
#include <iostream>
#include <string>
#include <map>


namespace timoo {
namespace driver {
namespace base {


enum class SensorType : std::uint8_t {
    UNKNOWN = 0,
    TIMOO16 = 1,
    TIMOO32 = 2,
    TIMOO1550 = 3
};


static std::map<std::string, SensorType> lidar_type_map {
    {"timoo_16", SensorType::TIMOO16},
    {"timoo_32", SensorType::TIMOO32},
    {"timoo_1550", SensorType::TIMOO1550},
};


} // namespace base
} // namespace driver
} // namespace timoo
