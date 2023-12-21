
#pragma once

#include <vector>
#include <memory>
#include <time.h>
#include <iostream>


#include "../../interface/base_parser.h"
#include "../../common/common.h"
#include "../../common/device_config.h"
#include "calibration.h"

namespace timoo {
namespace driver {



/** Special Defines for TM16 support **/
static const int TM16_FIRINGS_PER_BLOCK = 2;
static const int TM16_SCANS_PER_FIRING = 16;
static const float TM16_BLOCK_TDURATION = 98.304f;  // [µs]
static const float TM16_DSR_TOFFSET = 3.072f;        // [µs]
static const float TM16_FIRING_TOFFSET = 49.152f;    // [µs]

/**
 * Raw timoo packet constants and structures.
 */
static const int SIZE_BLOCK = 100;
static const int RAW_SCAN_SIZE = 3;
static const int SCANS_PER_BLOCK = 32;
static const int BLOCK_DATA_SIZE = (SCANS_PER_BLOCK * RAW_SCAN_SIZE);
static const float ROTATION_RESOLUTION = 0.01f;  // [deg]
static const uint16_t ROTATION_MAX_UNITS = 36000u;  // [deg/100]

// TM16 channel order
static const std::vector<int> TM16_CHANNEL_MAP{
    0, 2, 4, 6, 8, 10, 12, 14, 
    1, 3, 5, 7, 9, 11, 13, 15 
};


/// ///////////////////////////////
/// Package Data
/// ///////////////////////////////

// UnitData
struct UnitData
{
    float dist;
    float intensity;
};

// BlockData
class BlockData
{
public:
    void Load(const unsigned char* buf, int unit_num);

private:
    float angle_;
    float block_duration_;
    std::vector<UnitData> units_;

public:
    const float& angle() const { return angle_; };
    const float& block_duration() const { return block_duration_; };
    void set_angle(float ang) { this->angle_ = ang; };
    void set_block_duration(float ang) { this->block_duration_ = ang; };
    const std::vector<UnitData>& units() const { return units_; };
};

typedef std::shared_ptr<BlockData> BlockDataPtr;

// PackageData
class PackageData
{
public:
    // void Load(const unsigned char* data, 
    // int block_offset, int block_size, int block_num, int unit_num);
    void Load(const unsigned char* buf);

private:
    std::vector<BlockDataPtr> blocks_;

    double unix_sec_; // lidar interial data time

    double sys_sec_;

public:
    void set_sys_sec(double val) { sys_sec_ = val; };
    void set_unix_sec(double val) { unix_sec_ = val; };

    double unix_sec() const { return unix_sec_; };
    double sys_sec() const { return sys_sec_; };

    const std::vector<BlockDataPtr>& blocks() const { return blocks_; };
};

typedef std::shared_ptr<PackageData> PackageDataPtr;



class TM16DataParser : public BaseParser {

public:
    TM16DataParser() = default;
    ~TM16DataParser() = default;
    int Init(const base::DeviceConfig& config) override;
    int parse(const RawDataPtr raw_data) override;


private:
    void collectPoints(const std::shared_ptr<PackageData>& package, const BlockData& block);
    void setFrameEndInfo();

    /** 
     * Calibration file
     */
    timoo_pointcloud::Calibration calibration_;
    float sin_rot_table_[ROTATION_MAX_UNITS];
    float cos_rot_table_[ROTATION_MAX_UNITS];


    double last_angle_ = -1;
    double last_time_ = -1;
    // double start_angle_ = -1;
    // double start_time_ = -1;
    // double init_time_ = -1;

};


} // namespace driver
} // namespace timoo




