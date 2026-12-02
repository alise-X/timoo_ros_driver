#include "tms1_denoise.h"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <cstdint>

namespace timoo {
namespace driver {



bool TMS1Denoise::filter(uint8_t ring, double x, double y, double dist, double angle)
{
    if (ring >= 32) {
        std::cout << "[TMS1Denoise] Denoise ring " << static_cast<int>(ring)
                  << " is out of range [0,31], pass directly." << std::endl;
        return false;                       
    }

    if (!target_lines_[ring]) return false; 

    auto& buf = buffer_by_ring_[ring];

    Pt pt;
    pt.x = x;
    pt.y = y;
    pt.valid = std::isfinite(x) && std::isfinite(y);

    buf.push_back(pt);

    // The extra point before the window is needed to test the first is_break entry.
    while (static_cast<int>(buf.size()) > 2 * nbr_ + 2) buf.pop_front();

    // The first complete MATLAB window is available after 2*nbr+2 input points.
    if (static_cast<int>(buf.size()) < 2 * nbr_ + 2) {
        return false;
    }

    // The center corresponds to the current input point minus nbr.
    // return radialFilter(ring, nbr_ + 1);
    // 判定中心点 (mid_idx = nbr_)
    radial_invalid = radialFilter(ring, nbr_ + 1);
    if(!radial_invalid) {
        distance_invalid = distanceFilter(ring, dist);
    }

    return radial_invalid || distance_invalid;

}



bool TMS1Denoise::radialFilter(uint8_t ring, int mid_idx) const
{

    const auto& buf = buffer_by_ring_[ring];
    const int N = static_cast<int>(buf.size());
    const int lo = mid_idx - nbr_ - 1;  // Include the step into the first window point.
    const int hi = mid_idx + nbr_;      // Check through the final window point.

    if (lo < 0 || hi >= N) return false;

    // ---- 断点检测：只要有一个 dstep < step_break，就保留 ----
    for (int i = lo; i < hi; ++i) {
        // 如果有点无效，也是直接放行
        if (!buf[i].valid || !buf[i + 1].valid) return false;
        
        if (std::hypot(buf[i + 1].x - buf[i].x,
                       buf[i + 1].y - buf[i].y) < step_break_m_) {
            return false;  // 有点距过小，直接保留
        }
    }

    // ---- 直线1：原点到中心点 ----
    const double x0 = buf[mid_idx].x;
    const double y0 = buf[mid_idx].y;
    const double n1 = std::hypot(x0, y0);
    if (n1 < 1e-9) return true;   // 原心退化，滤除

    // ---- 直线2：窗口 PCA 主方向 ----
    const int w_lo = mid_idx - nbr_;
    const int n = 2 * nbr_ + 1; 
    double mx = 0, my = 0;
    std::vector<double> xs(n), ys(n);
    for (int i = 0; i < n; ++i) {
        xs[i] = buf[w_lo + i].x;
        ys[i] = buf[w_lo + i].y;
        mx += xs[i]; my += ys[i];
    }
    mx /= n; my /= n;

    double cxx = 0, cyy = 0, cxy = 0;
    for (int i = 0; i < n; ++i) {
        const double dx = xs[i] - mx;
        const double dy = ys[i] - my;
        cxx += dx * dx;  cyy += dy * dy;  cxy += dx * dy;
    }

    // Principal eigenvector of the symmetric 2x2 covariance matrix.
    const double lambda_max =
        0.5 * (cxx + cyy + std::hypot(cxx - cyy, 2.0 * cxy));
    double d2x;
    double d2y;
    if (std::abs(cxy) > std::abs(lambda_max - cxx)) {
        d2x = cxy;
        d2y = lambda_max - cxx;
    } else {
        d2x = lambda_max - cyy;
        d2y = cxy;
    }
    double d2_norm = std::hypot(d2x, d2y);
    if (d2_norm == 0.0) {
        d2x = 1.0;
        d2y = 0.0;
        d2_norm = 1.0;
    }

    double cc = std::abs((x0 * d2x + y0 * d2y) / (n1 * d2_norm));
    cc = std::min(1.0, std::max(0.0, cc));
    const double ang_deg = std::acos(cc) * 180.0 / M_PI;

    return ang_deg < radial_angle_thresh_deg_;
}

bool TMS1Denoise::distanceFilter(uint8_t ring,float dist)
{
    auto& h = history_[0];
    auto& h1 = history_[1];
    auto& h2 = history_[2];
    auto& h3 = history_[3];
    auto& h4 = history_[4];
    uint16_t gata = calcGata(dist);

    float delta = (dist > h3.dist) ? (dist - h3.dist) : (h3.dist - dist);

    float sample_gata;
    uint16_t temp_gata = std::min(h3.gata, gata);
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
    bool longer = (h3.dist > LONG_DIST_THRESHOLD || dist > LONG_DIST_THRESHOLD);

    bool invalid = true;
    if (longer) {
        if (h3.smooth || smooth)
            invalid = false;
    } else {
        if (h3.smooth && smooth)
            invalid = false;
    }


    // update history
    h3=h2;
    h2=h1;
    h1=h;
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