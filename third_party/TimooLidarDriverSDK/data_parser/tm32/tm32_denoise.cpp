#include "tm32_denoise.h"

namespace timoo {
namespace driver {


bool TM32Denoise::filter(uint8_t ring,
                         float dist)
{
    //判断ring是不是在0～32之间
    if (ring >= 32 || ring < 0) {
        std::cout << "[TM32Denoise] Denoise ring " << static_cast<int>(ring) << " is out of range [0,31], pass directly." << std::endl;
        return false;
    }

    if (!target_lines_[ring]) {
        // not in target lines, pass directly
        return false;
    }

    auto& h = history_[ring];
    uint16_t gata = calcGata(dist);

    float delta = (dist > h.dist) ? (dist - h.dist) : (h.dist - dist);

    float sample_gata;
    // if (h.gata == 1 && gata == 1)
    //     sample_gata = Sample_gata1_;
    // else if ((h.gata == 2) && (gata == 2))
    //     sample_gata = Sample_gata2_;
    // else if (h.gata == 3 && gata == 3)
    //     sample_gata = Sample_gata3_;
    // else
    //     sample_gata = Sample_gata4_;

    uint16_t temp_gata = std::min(h.gata, gata);
    if (temp_gata == 1) {
        sample_gata = Sample_gata1_;
    } else if (temp_gata == 2) {
        sample_gata = Sample_gata2_;
    }  else if (temp_gata == 3) {
        sample_gata = Sample_gata3_;
    }  else if (temp_gata == 4) {
        sample_gata = Sample_gata4_;
    }

    bool smooth = (delta < sample_gata);
    bool longer = (h.dist > LONG_DIST_THRESHOLD || dist > LONG_DIST_THRESHOLD);

    bool invalid = true;
    if (longer) {
        if (h.smooth || smooth)
            invalid = false;
    } else {
        if (h.smooth && smooth)
            invalid = false;
    }

    // update history
    h.dist   = dist;
    h.gata   = gata;
    h.smooth = smooth;

    if (h.last_judge || h.last_last_judge || h.last_last_last_judge ) {
        h.last_last_last_judge = h.last_last_judge;
        h.last_last_judge = h.last_judge;
        h.last_judge = invalid;
        return true;
    }

    h.last_last_last_judge = h.last_last_judge;
    h.last_last_judge = h.last_judge;
    h.last_judge = invalid;


    // if (invalid) {
    //     std::cout <<" invalid:" << invalid << ", h.dist:" << h.dist  << std::endl;
    // }

    return invalid;
}



} // namespace driver
} // namespace timoo



