#pragma once


#include <cstdint>
#include <limits>
#include <memory>
#include <vector>


namespace timoo {
namespace driver {
namespace base {

struct TimooPoint {

    float x = 0;
    float y = 0;
    float z = 0;
    std::uint8_t intensity = 0;
    float distance = 0;
    float angle = 0;
    float time = 0;
    float azimuth = 0;
    int ring_id = 0;

};

struct TimooPacketData {

    double timestamp = 0;
    int seq = 0;
    bool is_last_packet = false;
    int cut_point_index = 0;
    std::vector<TimooPoint> points;

};
using TimooPacketDataPtr = std::shared_ptr<TimooPacketData>;

struct TimooPointScan {

    double timestamp = 0;
    // TODO: Scan数据结构需定义

};
using TimooPointScanPtr = std::shared_ptr<TimooPointScan>;

struct TimooPointCloud {

    double timestamp = 0;
    std::vector<TimooPoint> points;

};
using TimooPointCloudPtr = std::shared_ptr<TimooPointCloud>;


} // namespace base
} // namespace driver
} // namespace timoo
