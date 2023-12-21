
#include "tm16_parser.h"

#include <cmath>
#include <climits>
#include <cstddef>
#include <memory>
#include <string>
#include <unistd.h>

namespace timoo {
namespace driver {

static inline double get_current_time_in_seconds() {
    auto now = std::chrono::system_clock::now();
    auto duration = now.time_since_epoch();
    return std::chrono::duration<double>(duration).count();
}


inline void setNaN(base::TimooPoint& point)
{
    point.x = nanf("");
    point.y = nanf("");
    point.z = nanf("");
    point.intensity = 0;  // Use 0 to represent invalid or undefined intensity;
}

inline float SQR(const float& val) { return val*val; }

void BlockData::Load(const unsigned char* buf, int unit_num)
{
    units_.resize(unit_num);

    // Channel units
    for (int i = 0; i < unit_num; ++i)
    {
        const unsigned char* p = buf + i * 3;
        units_[i].dist = *((unsigned short*)p);
        units_[i].intensity = *((unsigned char*)(p + 2)) * 1.0f;
    }
}

void PackageData::Load(const unsigned char* buf)
{

    int block_num = 12;
    int block_size = 100;
    int half_block_size = 50;
    int block_offset = 2;
    int unit_num = 16;

    // For blocks
    blocks_.clear();
    blocks_.reserve(block_num);

    int index = 0;
    float azimuth_diff = 20.0;
    float azimuth = 0;
    for (int i = 0; i < block_num; ++i)
    {
        // Calculate difference between current and next block's azimuth angle.
        azimuth = *((unsigned short*)(buf + index + block_offset)) ; // 转换为unsigned short类型的指针后读取其指向的值

        if (i < (block_num - 1))
        {
            float next_azimuth = *((unsigned short*)(buf + index + block_size + block_offset));

            float tmp_azimuth_diff = next_azimuth - azimuth;

            if(tmp_azimuth_diff > 0)
                azimuth_diff = tmp_azimuth_diff;
        }

        float block_duration = azimuth_diff / 2.0;
        
        // update block data
        blocks_.emplace_back(new BlockData());
        blocks_.back()->set_angle(azimuth);
        blocks_.back()->set_block_duration(block_duration);
        blocks_.back()->Load(buf + index + block_offset + 2 , unit_num);

        blocks_.emplace_back(new BlockData());
        blocks_.back()->set_angle((int)round(azimuth + block_duration) % 36000);
        blocks_.back()->set_block_duration(block_duration);
        blocks_.back()->Load(buf + index + block_offset + half_block_size, unit_num);

        index += block_size;
    }

    // time_ = rosTimeFromGpsTimestamp(buf + 1200); 
    // TODO: 临时添加为系统时间，最终应为根据对应的block解算的gps时间. 20231219.gongjie
    sys_sec_ = get_current_time_in_seconds();
}



int TM16DataParser::Init(const base::DeviceConfig& config) {

    cfg_ = config;

    if (cfg_.cut_angle > 0.0) {
        cfg_.cut_angle = int((360.0 + cfg_.cut_angle) * 100) % 36000;
    }

    calibration_.read(config.calibration_file);

    // Set up cached values for sin and cos of all the possible headings
    for (size_t rot_index = 0; rot_index < ROTATION_MAX_UNITS; ++rot_index) 
    {
        float rotation = (ROTATION_RESOLUTION * rot_index) * M_PI / 180.0;
        cos_rot_table_[rot_index] = cosf(rotation);
        sin_rot_table_[rot_index] = sinf(rotation);
    }

    return 0;
}


void TM16DataParser::collectPoints(const std::shared_ptr<PackageData>& package, const BlockData& block)
{

    float azimuth = block.angle() ;
    float block_duration = block.block_duration();
    float x, y, z, intensity;

    std::vector<base::TimooPoint> block_points;
    // From block buffer to PCL points
    for (int w = 0; w < TM16_SCANS_PER_FIRING; ++w)
    {
        // points_buffer_
        block_points.emplace_back();

        auto& unit = block.units()[w];
        auto& point = block_points.back(); 

        timoo_pointcloud::LaserCorrection &corrections = calibration_.laser_corrections[w];
 
        float distance = unit.dist * 0.005f; 
        if (unit.dist == 0 || distance > cfg_.max_distance || distance < cfg_.min_distance)
        {
            setNaN(point);
        }
        else
        {
            /** correct for the laser rotation as a function of timing during the firings **/
            float azimuth_corrected_f = azimuth + block_duration * (w * TM16_DSR_TOFFSET) / TM16_FIRING_TOFFSET;
            int azimuth_corrected = ((int)round(azimuth_corrected_f)) % 36000;
        
            // convert polar coordinates to Euclidean XYZ 
            float distance = unit.dist * calibration_.distance_resolution_m; 
            distance += corrections.dist_correction; 
            
            float cos_vert_angle = corrections.cos_vert_correction; 
            float sin_vert_angle = corrections.sin_vert_correction; 
            float cos_rot_correction = corrections.cos_rot_correction; 
            float sin_rot_correction = corrections.sin_rot_correction; 
    
            // cos(a-b) = cos(a)*cos(b) + sin(a)*sin(b) 
            // sin(a-b) = sin(a)*cos(b) - cos(a)*sin(b) 
            float cos_rot_angle = 
              cos_rot_table_[azimuth_corrected] * cos_rot_correction + 
              sin_rot_table_[azimuth_corrected] * sin_rot_correction;
            float sin_rot_angle = 
              sin_rot_table_[azimuth_corrected] * cos_rot_correction - 
              cos_rot_table_[azimuth_corrected] * sin_rot_correction;
    
            float horiz_offset = corrections.horiz_offset_correction;
            float vert_offset = corrections.vert_offset_correction;
    
            // Compute the distance in the xy plane (w/o accounting for rotation)
            /**the new term of 'vert_offset * sin_vert_angle'
             * was added to the expression due to the mathemathical
             * model we used.
             */
            float xy_distance = distance * cos_vert_angle - vert_offset * sin_vert_angle;
    
            // Calculate temporal X, use absolute value.
            float xx = xy_distance * sin_rot_angle - horiz_offset * cos_rot_angle;
            // Calculate temporal Y, use absolute value
            float yy = xy_distance * cos_rot_angle + horiz_offset * sin_rot_angle;
            if (xx < 0) xx=-xx;
            if (yy < 0) yy=-yy;
      
            // Get 2points calibration values,Linear interpolation to get distance
            // correction for X and Y, that means distance correction use
            // different value at different distance
            float distance_corr_x = 0;
            float distance_corr_y = 0;
            if (corrections.two_pt_correction_available) {
              distance_corr_x = 
                (corrections.dist_correction - corrections.dist_correction_x)
                  * (xx - 2.4) / (25.04 - 2.4) 
                + corrections.dist_correction_x;
              distance_corr_x -= corrections.dist_correction;
              distance_corr_y = 
                (corrections.dist_correction - corrections.dist_correction_y)
                  * (yy - 1.93) / (25.04 - 1.93)
                + corrections.dist_correction_y;
              distance_corr_y -= corrections.dist_correction;
            }
    
            float distance_x = distance + distance_corr_x;
            /**the new term of 'vert_offset * sin_vert_angle'
             * was added to the expression due to the mathemathical
             * model we used.
             */
            xy_distance = distance_x * cos_vert_angle - vert_offset * sin_vert_angle ;
            x = xy_distance * sin_rot_angle - horiz_offset * cos_rot_angle;
    
            float distance_y = distance + distance_corr_y;
            /**the new term of 'vert_offset * sin_vert_angle'
             * was added to the expression due to the mathemathical
             * model we used.
             */
            xy_distance = distance_y * cos_vert_angle - vert_offset * sin_vert_angle ;
            y = xy_distance * cos_rot_angle + horiz_offset * sin_rot_angle;
    
            // Using distance_y is not symmetric, but the velodyne manual
            // does this.
            /**the new term of 'vert_offset * cos_vert_angle'
             * was added to the expression due to the mathemathical
             * model we used.
             */
            z = distance_y * sin_vert_angle + vert_offset*cos_vert_angle;

            /** Intensity Calculation */
            float min_intensity = corrections.min_intensity;
            float max_intensity = corrections.max_intensity;
    
            intensity = unit.intensity;
    
            float focal_offset = 256 * SQR(1 - corrections.focal_distance / 13100);
            float focal_slope = corrections.focal_slope;
            intensity += focal_slope * (std::abs(focal_offset - 256 * 
              SQR(1 - unit.dist/65535)));
            intensity = (intensity < min_intensity) ? min_intensity : intensity;
            intensity = (intensity > max_intensity) ? max_intensity : intensity;

            /** Use standard ROS coordinate system (right-hand rule) */
            point.x = y;
            point.y = -x;
            point.z = z;
            point.intensity = intensity;
            point.distance = distance;
        }
    }

    for (int k = 0; k < TM16_SCANS_PER_FIRING; ++k) {
        pkt_data_->points.emplace_back(block_points[ TM16_CHANNEL_MAP[k] ]);
        pkt_data_->points.back().ring_id = k;
    }
}

void TM16DataParser::setFrameEndInfo() {

    pkt_data_->is_last_packet = true;
    pkt_data_->cut_point_index = pkt_data_->points.size();
    
}

int TM16DataParser::parse(const RawDataPtr raw_data) {

    // Get package data
    auto package = std::make_shared<PackageData>();
    package->Load(raw_data->d.data());

    if (pkt_data_ == nullptr) {
        pkt_data_ = std::make_shared<base::TimooPacketData>();
        pkt_data_->points.reserve(1000);
        pkt_data_->timestamp = package->sys_sec();
        pkt_data_->is_last_packet = false;
    } else {
        std::cout << "pkt is not null, is_last:" << pkt_data_->is_last_packet << std::endl;
    }

    // Parse package data
    for (BlockDataPtr block : package->blocks())
    {
        if (cfg_.cut_angle < 0.0 && block->angle() < last_angle_ ) {
            setFrameEndInfo();
        }

        if (cfg_.cut_angle > 0.0 && ((block->angle() >= cfg_.cut_angle && last_angle_ <= cfg_.cut_angle)  
                                      || (cfg_.cut_angle <= block->angle() && block->angle() < last_angle_)
                                      || (block->angle() < last_angle_ && last_angle_ < cfg_.cut_angle)
                                    )) {
            setFrameEndInfo();
        }

        // Collect points from block
        collectPoints(package, *block);
        
        // Record last info
        last_angle_ = block->angle();
    }

    // Record last info
    if (cfg_.use_lidar_clock) {
        last_time_ = package->unix_sec();
    } else {
        last_time_ = package->sys_sec();
    }

    return 0;
}



} // namespace driver
} // namespace timoo

