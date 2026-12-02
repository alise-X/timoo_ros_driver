
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <vector>
#include <memory>
#include <time.h>
#include <iostream>


#include "../../interface/base_parser.h"
#include "../../common/common.h"
#include "../../common/device_config.h"

namespace timoo {
namespace driver {


class TM1550DataParser : public BaseParser {

public:
    TM1550DataParser() = default;
    ~TM1550DataParser() = default;
    int Init(const base::DeviceConfig& config) override;
    int parse(const RawDataPtr raw_data) override;


private:
    struct BufferPoint {
        bool valid = false;
        float dis = 0.0f;
        base::TimooPoint p;
    };

    int packetDataParse(const RawDataPtr raw_data);
    void setFrameStartInfo(const double& timestamp);
    void setFrameEndInfo(const double& timestamp, int cut_index);

    static double calDistanceThreshold(double dis, float offset);

    static constexpr int kLineCount = 4;
    static constexpr int kBlockCount = 64;
    static constexpr int kPacketMinSize = 1220;
    static constexpr float kRotationResolution1550 = 0.001f;
    static constexpr uint32_t kRotationMaxUnits1550 = 360000u;

    std::array<float, kRotationMaxUnits1550> sin_rot_table_{};
    std::array<float, kRotationMaxUnits1550> cos_rot_table_{};

    std::array<std::deque<BufferPoint>, kLineCount> pre_points_{};

    int point_diff_ = 3;
    float distance_lvbo_ = 470.0f;
    float distance_scale_ = 0.9991f;

    int line_state_last_ = 0;
    bool line_state_flag_ = false;

};


} // namespace driver
} // namespace timoo




