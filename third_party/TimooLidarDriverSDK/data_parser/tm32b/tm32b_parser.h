#pragma once

#include <cstdint>
#include <vector>
#include <memory>
#include <atomic>
#include <time.h>

#include "interface/base_parser.h"
#include "interface/base_time.h"
#include "common/common.h"
#include "common/device_config.h"
#include <mutex>
#include <cmath>
#include <algorithm>

#include "data_parser/imu/imuParamGet.hpp"

namespace timoo {
namespace driver {
namespace tm32b {

static const double TM32_SINGLE_FIRING = 3.36 * 1e-4;
    

class TM32bDataParser : public BaseParser {
public:
    TM32bDataParser() = default;
    ~TM32bDataParser() = default;

    // Initialize parser with device config
    int Init(const base::DeviceConfig& config) override;

    // Parse raw packet data
    int parse(const RawDataPtr raw_data) override;

private:
    // packet parsing helpers (native implementation per WLR-722 manual)
    int packetDataParse(const RawDataPtr raw_data);
    int statusDataParse(const RawDataPtr raw_data);
    int IMUDataParse(const RawDataPtr raw_data);

    // timestamp / frame helpers
    void correctTimestamp(const base::Time& cur_pkt_time);
    void collectPoints();

    // calibration and tables (from product manual defaults)
    std::vector<float> vertical_angles_deg_{32};
    std::vector<float> horizontal_offsets_deg_{32};

    // helper flags
    bool calibration_loaded_ = false;
    // Last seen block azimuth (degrees) for frame boundary detection
    double last_azimuth_deg_ = -1.0;
    // Last seen point azimuth (degrees) across packets - used to detect per-point wrap within packets
    double last_point_azimuth_deg_ = -1.0;
    // Last seen frame id from packet tail (-1 = unknown)
    int32_t last_frame_id_ = -1;
    std::mutex decoder_mutex_;
    // Dynamic detection of frame_id offset in tail: helps when device variants place frame_id at different positions.
    int chosen_frame_id_offset_ = -1; // offset from tail (bytes)
    std::vector<int> frame_id_candidate_offsets_{56, 54, 58, 52, 60};
    std::map<int,int32_t> candidate_last_value_;
    std::map<int,int> candidate_score_;
    int candidate_samples_required_ = 4; // require a few samples for confidence
    // When a chosen offset is set, track stability of values; if values never change, disable frame_id usage
    int32_t chosen_frame_id_last_value_ = -1;
    int chosen_frame_id_stable_count_ = 0;
    int chosen_frame_id_stable_threshold_ = 64;
    // logging throttle: count packets and report candidate values only periodically
    int packet_since_last_log_ = 0;
    int candidate_report_interval_ = 128; // packets
    // persistence file for chosen offset
    std::string chosen_offset_persist_file_ = "/tmp/tm32b_chosen_offset";

    /*  Time compensation
     */
    double pkt_duration_;
    double block_duration_;
    double single_point_duration_;

    base::Time last_packet_time_;
    bool is_first_pkt_ = false;

    // IMU parser
    imu::ImuParamGet imu_param_;
};

} // namespace tm32b
} // namespace driver
} // namespace timoo
