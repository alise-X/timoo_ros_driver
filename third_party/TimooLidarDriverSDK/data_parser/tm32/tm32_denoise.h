#pragma once
#include <array>
#include <cstdint>
#include <cmath>
#include <vector>
#include <iostream>

namespace timoo {
namespace driver {

class TM32Denoise {

    const float LONG_DIST_THRESHOLD = 4096 * 0.0025;


public:
    TM32Denoise() {
        history_.fill({0, 0, false});
    }
    TM32Denoise(float g1,
                float g2,
                float g3,
                float g4)
        : Sample_gata1_(g1),
          Sample_gata2_(g2),
          Sample_gata3_(g3),
          Sample_gata4_(g4) {
        history_.fill({0, 0, false});
    }

    // return false -> drop point
    bool filter(uint8_t ring, float dist);
    
    void setTargetLines(const std::vector<int>& lines) {

        if (lines.empty()) {
            // if empty, set all lines to denoise
            std::cout << "[TM32Denoise] TargetLine is empty, set all lines to denoise." << std::endl;
            for (int i = 0; i < 32; ++i) {
                target_lines_[i] = true;
            }
            return;
        }

        for (const auto& line : lines) {
            if (line >=0 && line < 32) {
                target_lines_[line] = true;
            } else {
                std::cout << "[TM32Denoise] Denoise line " << line << " is out of range [0,32], ignore it." << std::endl;
            }
        }
    }

    void setDenoisThreshold(const std::vector<float>& thresholds) {
        if (thresholds.size() == 4) {

            Sample_gata1_ = thresholds[0] * Sample_gata1_;
            Sample_gata2_ = thresholds[1] * Sample_gata2_;
            Sample_gata3_ = thresholds[2] * Sample_gata3_;
            Sample_gata4_ = thresholds[3] * Sample_gata4_;

        } else {
            std::cout << "[TM32Denoise] Denoise threshold size " << thresholds.size() << " is invalid, should be 4." << std::endl;
        }
    }

private:
    struct Hist {
        float dist;
        uint16_t  gata;
        bool     smooth;
        bool last_judge;
        bool last_last_judge;
        bool last_last_last_judge;
    };

    std::array<Hist, 32> history_;

    std::vector<bool> target_lines_ = std::vector<bool>(32, false);

    // // 5hz
    // float Sample_gata1_ = 12 * 0.0025;
    // float Sample_gata2_ = 28 * 0.0025;32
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

    uint16_t calcGata(float d) {
        if (d < 1.1)       return 1;
        else if (d < 3.68) return 2;
        else if (d < 7.36) return 3;
        else               return 4;
    }
};

} // namespace driver
} // namespace timoo




