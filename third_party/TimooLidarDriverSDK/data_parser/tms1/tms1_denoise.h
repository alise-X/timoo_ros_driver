#pragma once
#include <array>
#include <cstdint>
#include <cmath>
#include <vector>
#include <deque>
#include <iostream>
#include <algorithm>

namespace timoo {
namespace driver {

class TMS1Denoise {

    const float LONG_DIST_THRESHOLD = 4096 * 0.0025;

public:
    TMS1Denoise() { target_lines_.fill(false); }

    // 返回 true 表示丢弃。
    // 双边窗：当前点前后各 nbr 点。
    // 返回值实际上对应的是 "当前输入点 - nbr" 的判定。
    // 调用方需要自己维护一个大小为 nbr 的延迟队列。
    bool filter(uint8_t ring, double x, double y, double dist, double angle);
    int                            nbr_ = 5;

    void setTargetLines(const std::vector<int>& lines) {

        if (lines.empty()) {
            // if empty, set all lines to denoise
            std::cout << "[TMS1Denoise] TargetLine is empty, set all lines to denoise." << std::endl;
            for (int i = 0; i < 32; ++i) {
                target_lines_[i] = true;
            }
            return;
        }

        for (const auto& line : lines) {
            if (line >=0 && line < 32) {
                target_lines_[line] = true;
            } else {
                std::cout << "[TMS1Denoise] Denoise line " << line << " is out of range [0,32], ignore it." << std::endl;
            }
        }
    }

    void setDenoiseThreshold(const std::vector<float>& thresholds) {
        if (thresholds.size() == 4) {

            Sample_gata1_ = thresholds[0] * Sample_gata1_;
            Sample_gata2_ = thresholds[1] * Sample_gata2_;
            Sample_gata3_ = thresholds[2] * Sample_gata3_;
            Sample_gata4_ = thresholds[3] * Sample_gata4_;

        } else {
            std::cout << "[TMS1Denoise] Denoise threshold size " << thresholds.size() << " is invalid, should be 4." << std::endl;
        }
    }

    void setDenoiseParameter(const std::vector<float>& parameter) {
        if (parameter.size() == 3) {
            nbr_ = static_cast<int>(parameter[0]);
            radial_angle_thresh_deg_ = parameter[1];
            step_break_m_ = parameter[2];
        } else {
            std::cout << "[TMS1Denoise] Denoise parameter size " << parameter.size() << " is invalid, should be 3." << std::endl;
        }
    }


private:
    struct Pt {
        double x = 0.0;
        double y = 0.0;
        bool     valid = false;
    };

    struct Hist {
        float dist;
        uint16_t  gata;
        bool     smooth;
        bool last_judge;
        bool last_last_judge;
        bool last_last_last_judge;
    };

    std::array<bool, 32>           target_lines_{};
    std::array<std::deque<Pt>, 32> buffer_by_ring_;     // 每个 ring 独立
    std::array<Hist, 32>           history_;
    
    float                          radial_angle_thresh_deg_ = 5.0f;
    float                          step_break_m_            = 0.0001f; // 建议值
    
    bool radial_invalid = false;
    bool distance_invalid = false;

    // // 5hz
    // float Sample_gata1_ = 12 * 0.0025;
    // float Sample_gata2_ = 28 * 0.0025;
    // float Sample_gata3_ = 48 * 0.0025;
    // float Sample_gata4_ = 2048 * 0.0025;
    // 10hz
    float Sample_gata1_ = 16 * 0.0025;
    float Sample_gata2_ = 52 * 0.0025;
    float Sample_gata3_ = 96 * 0.0025;
    float Sample_gata4_ = 2048 * 0.0025;
    // // 20hz
    // float Sample_gata1_ = 28 * 0.0025;
    // float Sample_gata2_ = 80 * 0.0025;
    // float Sample_gata3_ = 140 * 0.0025;
    // float Sample_gata4_ = 2048 * 0.0025;

    uint16_t calcGata(float d) const {
        if (d < 1.1f)       return 1;
        else if (d < 3.68f) return 2;
        else if (d < 7.36f) return 3;
        else                return 4;
    }

    bool distanceFilter(uint8_t ring,float dist);
    bool radialFilter(uint8_t ring, int mid_idx) const;
};

} // namespace driver
} // namespace timoo