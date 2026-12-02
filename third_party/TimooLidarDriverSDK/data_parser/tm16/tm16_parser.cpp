#include "tm16_parser.h"

#include <cmath>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unistd.h>
#include <chrono>
#include <iomanip>
#include <ctime>
#include <sstream>
#include <fstream>

namespace timoo {
namespace driver {

// ========== 新增：辅助工具函数 ==========
static inline double get_current_time_in_seconds() {
    auto now = std::chrono::system_clock::now();
    auto duration = now.time_since_epoch();
    return std::chrono::duration<double>(duration).count();
}

static inline std::string bytesToHexString(const unsigned char* data, size_t size) {
    std::ostringstream stream;
    stream << std::hex << std::setfill('0');
    for (size_t index = 0; index < size; ++index) {
        stream << "0x" << std::setw(2) << static_cast<int>(data[index]);
        if (index + 1 < size) {
            stream << ' ';
        }
    }
    return stream.str();
}

static inline uint16_t readBigEndianU16(const unsigned char* data) {
    return (static_cast<uint16_t>(data[0]) << 8) |
           static_cast<uint16_t>(data[1]);
}

static inline uint32_t readBigEndianU32(const unsigned char* data) {
    return (static_cast<uint32_t>(data[0]) << 24) |
           (static_cast<uint32_t>(data[1]) << 16) |
           (static_cast<uint32_t>(data[2]) << 8) |
           static_cast<uint32_t>(data[3]);
}

static inline std::string currentSystemTimeString() {
    using namespace std::chrono;
    const auto now = system_clock::now();
    const auto now_time_t = system_clock::to_time_t(now);
    const auto micros = duration_cast<microseconds>(now.time_since_epoch()) % seconds(1);

    std::tm local_time {};
    localtime_r(&now_time_t, &local_time);

    std::ostringstream stream;
    stream << std::put_time(&local_time, "%Y-%m-%d %H:%M:%S")
           << '.' << std::setw(6) << std::setfill('0') << micros.count();
    return stream.str();
}

static std::string xorCompress(const std::string& data, char key = 0x7A) {
    std::string out = data;
    for (auto& c : out) {
        c ^= key;
    }
    return out;
}

inline void setNaN(base::TimooPoint& point)
{
    point.x = nanf("");
    point.y = nanf("");
    point.z = nanf("");
    point.intensity = 0;
}

inline float SQR(const float& val) { return val*val; }

void BlockData::Load(const unsigned char* buf, int unit_num)
{
    units_.resize(unit_num);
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

    blocks_.clear();
    blocks_.reserve(block_num);

    // ========== 新增：解析调试时间戳（微秒，小时内循环） ==========
    debug_timestamp_ = (static_cast<uint32_t>(buf[1203]) << 24) |
                       (static_cast<uint32_t>(buf[1202]) << 16) |
                       (static_cast<uint32_t>(buf[1201]) << 8)  |
                       static_cast<uint32_t>(buf[1200]);

    int index = 0;
    float azimuth_diff = 20.0;
    float azimuth = 0;

    // ========== 新增：解析数据包首方位角 ==========
    package_angle_ = *((unsigned short*)(buf + index + block_offset));

    for (int i = 0; i < block_num; ++i)
    {
        azimuth = *((unsigned short*)(buf + index + block_offset));

        if (i < (block_num - 1))
        {
            float next_azimuth = *((unsigned short*)(buf + index + block_size + block_offset));
            float tmp_azimuth_diff = next_azimuth - azimuth;
            if(tmp_azimuth_diff > 0)
                azimuth_diff = tmp_azimuth_diff;
        }

        float block_duration = azimuth_diff / 2.0;
        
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
}

int TM16DataParser::Init(const base::DeviceConfig& config) {
    cfg_ = config;

    // ========== 新增：重置所有状态标志 ==========
    is_first_pkt_ = true;
    is_first_pkt_status_check_ = true;
    is_first_status_pkt_ = true;
    last_debug_timestamp_ = 0;
    last_packet_angle_ = -1;
    last_angle_ = -1;
    last_laser_work_status_ = 0;
    last_board_link_status_ = 0;
    last_speed_uniformity_ = 0;
    last_gps_status_ = false;
    sync_abnormal_log_enabled_.store(false, std::memory_order_relaxed);
    sync_abnormal_log_frames_left_.store(0, std::memory_order_relaxed);


    // ========== 新增：日志文件初始化 ==========
    {
        std::lock_guard<std::mutex> lock(log_mutex_);
        log_file_path_.clear();
        if (log_file_.is_open()) {
            log_file_.close();
        }
        if (!cfg_.log_path.empty()) {
            const auto now = std::chrono::system_clock::now();
            const auto timestamp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                now.time_since_epoch()).count();

            std::ostringstream filename_stream;
            filename_stream << "tm" << timestamp_ms << ".log";

            if (!cfg_.log_path.empty() && cfg_.log_path.back() == '/') {
                log_file_path_ = cfg_.log_path + filename_stream.str();
            } else {
                log_file_path_ = cfg_.log_path + "/" + filename_stream.str();
            }

            log_file_.open(log_file_path_, std::ios::out | std::ios::binary | std::ios::app);
            if (!log_file_.is_open()) {
                std::cerr << "[TM16DataParser] Error: Unable to open log file at " << log_file_path_ << std::endl;
            }
        }
    }

    if (cfg_.cut_angle > 0.0) {
        cfg_.cut_angle = int((360.0 + cfg_.cut_angle) * 100) % 36000;
    }

    if (cfg_.min_angle<0 || cfg_.min_angle > 360 || cfg_.max_angle<0||cfg_.min_angle>360||cfg_.min_angle == cfg_.max_angle)
    {
        cfg_.min_angle = 0;
        cfg_.max_angle = 36000;
    }else{
        cfg_.min_angle  = cfg_.min_angle *100 ;
        cfg_.max_angle = cfg_.max_angle * 100 ;
    }

    std::cout << "minangle: " << cfg_.min_angle << " maxangle: " << cfg_.max_angle <<std::endl;
    std::cout << "cfg_.cut_angle: " << cfg_.cut_angle << std::endl;

    int num_lasers = 16;
    calibration_.laser_corrections.clear();
    calibration_.num_lasers = num_lasers;
    calibration_.distance_resolution_m = 0.005;
    calibration_.laser_corrections.resize(num_lasers);

    for (size_t rot_index = 0; rot_index < ROTATION_MAX_UNITS; ++rot_index) 
    {
        float rotation = (ROTATION_RESOLUTION * rot_index) * M_PI / 180.0;
        cos_rot_table_[rot_index] = cosf(rotation);
        sin_rot_table_[rot_index] = sinf(rotation);
    }

    pkt_duration_ = SINGLE_FIRING * 32.0 * 12.0;
    block_duration_ = SINGLE_FIRING * 16.0;
    single_point_duration_ = SINGLE_FIRING;

    gps_status_ = false;

    if (cfg_.denoise_enable) {
        denoise_.reset(new TM16Denoise());
        denoise_->setTargetLines(cfg_.denoise_line);
        denoise_->setDenoisThreshold(cfg_.denoise_threshold);
    }

    imu_param_ = imu::ImuParamGet(0.0);

    return 0;
}

void TM16DataParser::collectPoints(const std::shared_ptr<PackageData>& package, const BlockData& block, const double& block_start_time)
{
    float azimuth = block.angle() ;
    float block_duration = block.block_duration();
    float x, y, z, intensity;

    bool invalid_azimuth_range = true;
    if ((azimuth >= cfg_.min_angle && azimuth <= cfg_.max_angle && cfg_.min_angle < cfg_.max_angle)
        || (cfg_.min_angle > cfg_.max_angle && (azimuth <= cfg_.max_angle || azimuth >= cfg_.min_angle)))
    {
        invalid_azimuth_range = false;
    }
    if (invalid_azimuth_range) { return; }

    static std::vector<base::TimooPoint> last_block_points;
    std::vector<base::TimooPoint> block_points;
    std::vector<bool> last_block_status;
    last_block_status.resize(TM16_SCANS_PER_FIRING);

    for (int w = 0; w < TM16_SCANS_PER_FIRING; ++w)
    {
        block_points.emplace_back();
        auto& unit = block.units()[w];
        auto& point = block_points.back(); 

        timoo_pointcloud::LaserCorrection &corrections = calibration_.laser_corrections[w];
 
        // float distance = unit.dist * 0.01f * cfg_.distance_resolution; 
        float distance = unit.dist * 0.01f * distance_resolution_;
        if (denoise_) {
            last_block_status[w] = denoise_->filter(corrections.laser_ring, distance);
        } 

        if (unit.dist == 0 || distance > cfg_.max_distance || distance < cfg_.min_distance)
        {
            setNaN(point);
            point.ring_id = corrections.laser_ring;
            point.time = block_start_time + w * single_point_duration_ * 1e-3;
        } 
        else
        {
            float azimuth_corrected_f = azimuth + block_duration * (w * TM16_DSR_TOFFSET) / TM16_FIRING_TOFFSET;
            int azimuth_corrected = ((int)round(azimuth_corrected_f)) % 36000;
        
            distance += corrections.dist_correction; 
            
            float cos_vert_angle = corrections.cos_vert_correction; 
            float sin_vert_angle = corrections.sin_vert_correction; 
            float cos_rot_correction = corrections.cos_rot_correction; 
            float sin_rot_correction = corrections.sin_rot_correction; 
    
            float cos_rot_angle = 
              cos_rot_table_[azimuth_corrected] * cos_rot_correction + 
              sin_rot_table_[azimuth_corrected] * sin_rot_correction;
            float sin_rot_angle = 
              sin_rot_table_[azimuth_corrected] * cos_rot_correction - 
              cos_rot_table_[azimuth_corrected] * sin_rot_correction;
    
            float horiz_offset = corrections.horiz_offset_correction;
            float vert_offset = corrections.vert_offset_correction;
    
            float xy_distance = distance * cos_vert_angle - vert_offset * sin_vert_angle;
    
            float xx = xy_distance * sin_rot_angle - horiz_offset * cos_rot_angle;
            float yy = xy_distance * cos_rot_angle + horiz_offset * sin_rot_angle;
            if (xx < 0) xx=-xx;
            if (yy < 0) yy=-yy;
      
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
            xy_distance = distance_x * cos_vert_angle - vert_offset * sin_vert_angle ;
            x = xy_distance * sin_rot_angle - horiz_offset * cos_rot_angle;
    
            float distance_y = distance + distance_corr_y;
            xy_distance = distance_y * cos_vert_angle - vert_offset * sin_vert_angle ;
            y = xy_distance * cos_rot_angle + horiz_offset * sin_rot_angle;
    
            z = distance_y * sin_vert_angle + vert_offset*cos_vert_angle;

            float min_intensity = corrections.min_intensity;
            float max_intensity = corrections.max_intensity;
    
            intensity = unit.intensity;
    
            float focal_offset = 256 * SQR(1 - corrections.focal_distance / 13100);
            float focal_slope = corrections.focal_slope;
            intensity += focal_slope * (std::abs(focal_offset - 256 * 
              SQR(1 - unit.dist/65535)));
            intensity = (intensity < min_intensity) ? min_intensity : intensity;
            intensity = (intensity > max_intensity) ? max_intensity : intensity;

            double time = block_start_time + w * single_point_duration_ * 1e-3;

            point.x = y;
            point.y = -x;
            point.z = z;
            point.intensity = intensity;
            point.distance = distance;
            point.azimuth = azimuth_corrected;
            point.ring_id = corrections.laser_ring;
            point.time = time;
        }
    }

    if (last_block_points.empty()) {
        last_block_points = block_points;
        return;
    }

    for (int m = 0; m < last_block_status.size(); m++) {
        if (last_block_status[m]) {
            setNaN(last_block_points[m]);
        }
    }

    if (cfg_.organize_cloud) {
        for (int k = 0; k < TM16_SCANS_PER_FIRING; ++k) {
            pkt_data_->points.emplace_back(last_block_points[ TM16_CHANNEL_MAP[k] ]);
        }
    } else {
        pkt_data_->points.insert(pkt_data_->points.end(), last_block_points.begin(), last_block_points.end());
    }
    last_block_points = block_points;
}

void TM16DataParser::setFrameStartInfo(const double& timestamp)
{
    pkt_data_ = std::make_shared<base::TimooPacketData>();
    pkt_data_->points.reserve(33800);
    pkt_data_->is_last_packet = false;
    pkt_data_->timestamp = timestamp;
}

void TM16DataParser::setFrameEndInfo(const double& timestamp) 
{
    pkt_data_->is_last_packet = true;
    pkt_data_->cut_point_index = pkt_data_->points.size();    
    pkt_data_->cut_point_time = timestamp;
}

void TM16DataParser::correctTimestamp(const base::Time& cur_pkt_time) 
{
    if (is_first_pkt_) {
        last_time_ = cur_pkt_time;
        is_first_pkt_ = false;
        return;
    }

    pkt_duration_ = (cur_pkt_time - last_time_).toSec() * 1000.0 - 0.001;
    block_duration_ = pkt_duration_ / 24.0;
    single_point_duration_ = block_duration_ / 16.0;
}

inline base::Time getLidarSystemTime(double system_time_sec, uint32_t timestamp) {
    static const int HOUR_TO_SEC = 3600;
    base::Time stamp;
    uint32_t time_hour = (int)floor(system_time_sec) / HOUR_TO_SEC;

    stamp = base::Time((time_hour * HOUR_TO_SEC) + ((timestamp) / 1000000.0),
                                ((timestamp) % 1000000) * 1000); 

    return stamp;
}

base::Time TM16DataParser::extractPacketTime(const RawDataPtr raw_data) {
    static const int HOUR_TO_SEC = 3600;
    uint32_t timestamp = ((uint8_t)raw_data->d[1203] << 24) | ((uint8_t)raw_data->d[1202] << 16) | 
                         ((uint8_t)raw_data->d[1201] << 8) | (uint8_t)raw_data->d[1200]; 
    
    double system_time_sec = raw_data->time.toSec();
    return getLidarSystemTime(system_time_sec, timestamp);
}

// ========== 新增：异常日志窗口控制函数 ==========
void TM16DataParser::triggerSyncAbnormalLogging() {
    sync_abnormal_log_enabled_.store(true, std::memory_order_relaxed);
    sync_abnormal_log_frames_left_.store(kSyncLogFrames, std::memory_order_relaxed);
}

bool TM16DataParser::consumeSyncAbnormalLogFrame() {
    if (!sync_abnormal_log_enabled_.load(std::memory_order_relaxed)) {
        return false;
    }

    int remaining = sync_abnormal_log_frames_left_.load(std::memory_order_relaxed);
    while (remaining > 0) {
        if (sync_abnormal_log_frames_left_.compare_exchange_weak(
                remaining, remaining - 1, std::memory_order_relaxed)) {
            if (remaining - 1 == 0) {
                sync_abnormal_log_enabled_.store(false, std::memory_order_relaxed);
            }
            return true;
        }
    }

    sync_abnormal_log_enabled_.store(false, std::memory_order_relaxed);
    return false;
}

// ========== 新增：日志写入函数 ==========
void TM16DataParser::writeLogLine(const std::string& line) {
    if (log_file_path_.empty()) {
        return;
    }

    std::lock_guard<std::mutex> lock(log_mutex_);
    if (!log_file_.is_open()) {
        std::cerr << "[TM16DataParser] Error: Unable to open log file at " << log_file_path_ << std::endl;
        return;
    }
    
    std::string log_str = "[" + currentSystemTimeString() + "] " + line;
    log_file_ << log_str << std::endl;
}

// ========== 新增：点云包状态检测函数 ==========
void TM16DataParser::checkLidarStatus(const uint32_t& debug_timestamp, const double& packet_angle) {
    if (!cfg_.debug_mode) {
        last_debug_timestamp_ = debug_timestamp;
        last_packet_angle_ = packet_angle;
        is_first_pkt_status_check_ = false;
        return;
    }   

    if (is_first_pkt_status_check_) {
        last_debug_timestamp_ = debug_timestamp;
        last_packet_angle_ = packet_angle;
        is_first_pkt_status_check_ = false;
        return;
    }

    constexpr uint32_t kTimestampWrapUs = 3600000000U;
    uint32_t time_diff_threshold = 1600;
    bool has_status_issue = false;
    uint32_t time_diff = 0;

    if (debug_timestamp >= last_debug_timestamp_) {
        time_diff = debug_timestamp - last_debug_timestamp_;
    } else {
        time_diff = (kTimestampWrapUs - last_debug_timestamp_) + debug_timestamp;
    }
    if (time_diff > time_diff_threshold) {
        has_status_issue = true;
        std::cout << "[TM16DataParser] Warning: Time diff = " << time_diff 
                  << " us, threshold = " << time_diff_threshold << " us." << std::endl;
    }

    double angle_diff_threshold = 600;
    double angle_diff = std::abs(packet_angle - last_packet_angle_);
    if (angle_diff > 18000.0) {
        angle_diff = 36000.0 - angle_diff;
    }
    if (angle_diff > angle_diff_threshold) {
        has_status_issue = true;
        std::cout << "[TM16DataParser] Warning: Angle diff = " << angle_diff 
                  << " (0.01deg), threshold = " << angle_diff_threshold << std::endl;
    }

    if (has_status_issue) {
        triggerSyncAbnormalLogging();

        std::ostringstream log_line;
        log_line << std::fixed << std::setprecision(6) 
                 << "-------------------------------------\n"
                 << " [Packet Abnormal] current time: " << debug_timestamp
                 << ", last time: " << last_debug_timestamp_ << "\n"
                 << " current angle: " << packet_angle
                 << ", last angle: " << last_packet_angle_ << "\n"
                 << " time diff: " << time_diff << " us"
                 << ", angle diff: " << angle_diff << " (0.01deg)";
        writeLogLine(log_line.str());
    }

    last_debug_timestamp_ = debug_timestamp;
    last_packet_angle_ = packet_angle;
}

int TM16DataParser::packetDataParse(const RawDataPtr raw_data)
{
    auto package = std::make_shared<PackageData>();
    base::Time packet_time = raw_data->time;

    if (cfg_.use_gps_clock && gps_status_) {
        packet_time = extractPacketTime(raw_data);
        package->set_unix_sec(packet_time);
    } else {
        package->set_sys_sec(raw_data->time);
    }

    package->Load(raw_data->d.data());
    
    setFrameStartInfo(packet_time.toSec());
    correctTimestamp(packet_time);

    double block_start_time = packet_time.toSec() - pkt_duration_ * 1e-3;
    for (BlockDataPtr block : package->blocks())
    {
        if (cfg_.cut_angle < 0.0 && block->angle() < last_angle_ ) {
            setFrameEndInfo(block_start_time);
        }

        if (cfg_.cut_angle > 0.0 && ((block->angle() >= cfg_.cut_angle && last_angle_ < cfg_.cut_angle)  
                                      || (cfg_.cut_angle <= block->angle() && block->angle() < last_angle_)
                                      || (block->angle() < last_angle_ && last_angle_ < cfg_.cut_angle)
                                    )) {
            setFrameEndInfo(block_start_time);
        }

        collectPoints(package, *block, block_start_time);
        block_start_time += block_duration_ * 1e-3;
        
        last_angle_ = block->angle();
    }

    // ========== 新增：调用状态检测 ==========
    checkLidarStatus(package->debug_timestamp(), package->package_angle());

    last_time_ = packet_time;
    return 0;
}

int TM16DataParser::imuparse(const RawDataPtr raw_data)
{
    uint32_t time = (raw_data->d[8] << 24) + (raw_data->d[9] << 16) + (raw_data->d[10] << 8) + raw_data->d[11];
    int16_t Accel_x = (raw_data->d[12] << 8) + raw_data->d[13];
    int16_t Accel_y = (raw_data->d[14] << 8) + raw_data->d[15];
    int16_t Accel_z = (raw_data->d[16] << 8) + raw_data->d[17];

    int16_t Gyro_x = (raw_data->d[18] << 8) + raw_data->d[19];
    int16_t Gyro_y = (raw_data->d[20] << 8) + raw_data->d[21];
    int16_t Gyro_z = (raw_data->d[22] << 8) + raw_data->d[23];

    int16_t temperature = (raw_data->d[24] << 8) + raw_data->d[25];
    temperature = temperature / 32;
    if (temperature > 1023) {
        temperature = temperature - 2048;
    }
    temperature = temperature * 0.125 + 23;

    static const float accel_scale = 9.8 / 5460.0f;
    static const float gyro_scale = (M_PI / 180.0f) * 1000.0f / 32800.0f;

    float accel_offset_drift = 0;
    float gyro_offset_drift = 0;

    float a_x = static_cast<int16_t>(Accel_x) * accel_scale - accel_offset_drift;
    float a_y = static_cast<int16_t>(Accel_y) * accel_scale - accel_offset_drift;
    float a_z = static_cast<int16_t>(Accel_z) * accel_scale - accel_offset_drift;

    float g_x = static_cast<int16_t>(Gyro_x) * gyro_scale - gyro_offset_drift;
    float g_y = static_cast<int16_t>(Gyro_y) * gyro_scale - gyro_offset_drift;
    float g_z = static_cast<int16_t>(Gyro_z) * gyro_scale - gyro_offset_drift;

    double system_time_sec = raw_data->time.toSec();
    base::Time imu_time = getLidarSystemTime(system_time_sec, time);
    
    bool imu_ready = imu_param_.imuGet(g_x, g_y, g_z, a_x, a_y, a_z, imu_time.toSec(), true);

    pkt_data_ = std::make_shared<base::TimooPacketData>();
    if (imu_ready) {
            auto &imu=imu_param_.imu_result_;
            //pkt_data_->timestamp = imu_time.toSec();
            //pkt_data_->imu_data.time = imu_time.toSec();
            pkt_data_->timestamp = system_time_sec;
            pkt_data_->imu_data.time = system_time_sec;
            pkt_data_->imu_data.Accel_x=imu.x_acc;
            pkt_data_->imu_data.Accel_y=imu.y_acc;
            pkt_data_->imu_data.Accel_z=imu.z_acc;
            pkt_data_->imu_data.Gyro_x=imu.x_angle;
            pkt_data_->imu_data.Gyro_y=imu.y_angle;
            pkt_data_->imu_data.Gyro_z=imu.z_angle;
            pkt_data_->imu_data.q0=imu.q0;
            pkt_data_->imu_data.q1=imu.q1;
            pkt_data_->imu_data.q2=imu.q2;
            pkt_data_->imu_data.q3=imu.q3;
            pkt_data_->is_imu = true;
    } else {
        pkt_data_ = nullptr;
    }
    
    return 0;
}

void TM16DataParser::checkGPSStatus(const RawDataPtr raw_data) {
    if (raw_data->d[1000] == 0xaa && raw_data->d[1001] == 0x55) {
        gps_status_ = true;
    } else {
        gps_status_ = false;
    }
}

int TM16DataParser::statusDataParse(const RawDataPtr raw_data)
{
    checkGPSStatus(raw_data);
    const unsigned char* data = raw_data->d.data();

    

    // ========== 新增：调试模式下状态检测与日志 ==========
    if (cfg_.debug_mode) {
        const uint16_t laser_work_status = readBigEndianU16(data + 812);
        const uint32_t board_link_status = readBigEndianU32(data + 814);
        const uint16_t actual_speed = readBigEndianU16(data + 818);
        const uint32_t speed_uniformity = readBigEndianU32(data + 820);
        const int16_t temperature = static_cast<int16_t>(readBigEndianU16(data + 824));

        const bool laser_work_ok = (laser_work_status == 0);
        const bool board_link_ok = (board_link_status == 0);
        const bool speed_uniformity_ok = (speed_uniformity <= 10);

        const bool has_status_issue =
            !laser_work_ok || !board_link_ok || !speed_uniformity_ok;

        bool status_changed = false;
        if (is_first_status_pkt_) {
            is_first_status_pkt_ = false;
            if (has_status_issue) {
                triggerSyncAbnormalLogging();
                status_changed = true;
            }
        } else {
            bool laser_board_change =
                (laser_work_status != last_laser_work_status_) ||
                (board_link_status != last_board_link_status_);

            bool speed_bad = (speed_uniformity > 10) && (speed_uniformity != last_speed_uniformity_);
            bool speed_back_good = (last_speed_uniformity_ >10) && (speed_uniformity <=10);
            bool speed_status_change = speed_bad || speed_back_good;

            status_changed = laser_board_change || speed_status_change;

            if(status_changed){
                triggerSyncAbnormalLogging();
            }
        }

        last_laser_work_status_ = laser_work_status;
        last_board_link_status_ = board_link_status;
        last_speed_uniformity_ = speed_uniformity;
        last_gps_status_ = gps_status_;

        const bool should_log_status = consumeSyncAbnormalLogFrame();

        if (should_log_status) {
            std::ostringstream log_line;
            log_line << "[TM16DataParser] Status packet "
                     << (has_status_issue ? "ABNORMAL" : "normal")
                     << (status_changed ? " [STATUS CHANGED]" : "")
                     << "\n gps_status=" << (gps_status_ ? "OK" : "NOT_OK")
                     << "\n laser_work_status=" << bytesToHexString(data + 812, 2)
                     << "\n board_link_status=" << bytesToHexString(data + 814, 4)
                     << "\n actual_speed=" << actual_speed
                     << "\n speed_uniformity=" << speed_uniformity
                     << "\n temperature=" << (temperature - 45)
                     << "\n distance_resolution=" << distance_resolution_;
            writeLogLine(log_line.str());
        }
    }   

    // 垂直角校准参数解析（仅首次有效）
    if (vertical_calibrate_updated_) { return 0; }

    

    vertical_angle_list_.resize(16);
    for(int i = 0; i < 16; i++) {
        Float4Byte float4byte;
        for(int j = 0 ; j < 4 ; j++) {
            float4byte.bytes[j] = raw_data->d[834 + 4*i + j];
        }

        if(float4byte.value >= -16 + i*2 && float4byte.value <= -14 + i*2) {
            vertical_angle_list_[TM16_CHANNEL_MAP[i]] = float4byte.value;
        } else {
            vertical_angle_list_[i] = TM16_CHANNEL_TO_ANGLE_VALUE[i];
        }
    }

    for(int i = 0; i < 16; i++) {
        timoo_pointcloud::LaserCorrection &corrections = calibration_.laser_corrections[i];
        calibration_.laser_corrections[i].vert_correction = vertical_angle_list_[i] * M_PI /180;
        calibration_.laser_corrections[i].cos_vert_correction = cosf(calibration_.laser_corrections[i].vert_correction);
        calibration_.laser_corrections[i].sin_vert_correction = sinf(calibration_.laser_corrections[i].vert_correction);
        calibration_.laser_corrections[i].laser_ring = i;
    }

    int num_lasers = 16;
    double next_angle = -std::numeric_limits<double>::infinity();
    for (int ring = 0; ring < num_lasers; ++ring) {
        double min_seen = std::numeric_limits<double>::infinity();
        int next_index = num_lasers;
        for (int j = 0; j < num_lasers; ++j) {
            double angle = calibration_.laser_corrections[j].vert_correction;
            if (next_angle < angle && angle < min_seen) {
            min_seen = angle;
            next_index = j;
            }
        }
        if (next_index < num_lasers) {
            calibration_.laser_corrections[next_index].laser_ring = ring;
            next_angle = min_seen;
        }
    }

    // ========== 获取距离分辨率 ==========
    if(cfg_.distance_resolution == -1) {
        uint8_t target_byte = static_cast<uint8_t>(data[328]);
        if (target_byte == 0x03) {
            distance_resolution_ = 0.25f;
        } else {
            distance_resolution_ = 0.5f;
        }
        if(cfg_.debug_mode) {
            std::cout << "[TM16DataParser] Distance resolution auto set to: " << distance_resolution_ << std::endl;
        }
    }else{
        distance_resolution_ = cfg_.distance_resolution;
    }
    
    vertical_calibrate_updated_ = true;
    return 0;
}

void TM16DataParser::printVerticalCalibWarning() {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
        now - last_vertical_calib_warning_time_
    ).count();
    
    if (elapsed >= 1) {
        std::cout << "[TM16DataParser] vertical angle calibration not update, please check status packet!" << std::endl;
        last_vertical_calib_warning_time_ = now;
    }
}

int TM16DataParser::parse(const RawDataPtr raw_data) {
    if (raw_data->type == DataType::STATUS) {
        return statusDataParse(raw_data);
    } else if (raw_data->type == DataType::PACKET) {
        if (!vertical_calibrate_updated_) {
            printVerticalCalibWarning();
        }
        return packetDataParse(raw_data);
    } else if(raw_data->type == DataType::IMU) {
        return imuparse(raw_data);
    } else {
        return -1;
    }
    return 0;
}

// ========== 新增：析构函数关闭日志文件 ==========
TM16DataParser::~TM16DataParser() {
    std::lock_guard<std::mutex> lock(log_mutex_);
    if (log_file_.is_open()) {
        log_file_.close();
    }
}

} // namespace driver
} // namespace timoo
