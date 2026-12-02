#include "tm32_parser.h"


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
#include <cstdlib>
#include <fstream>
#include <sstream>


namespace timoo {
namespace driver {
namespace tm32{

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

void TM32DataParser::triggerSyncAbnormalLogging() {
    sync_abnormal_log_enabled_.store(true, std::memory_order_relaxed);
    sync_abnormal_log_frames_left_.store(kSyncLogFrames, std::memory_order_relaxed);
}

bool TM32DataParser::consumeSyncAbnormalLogFrame() {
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
    int unit_num = 32;

    // For blocks
    blocks_.clear();
    blocks_.reserve(block_num);

    debug_timestamp_ = (static_cast<uint32_t>(buf[1203]) << 24) |
                        (static_cast<uint32_t>(buf[1202]) << 16) |
                        (static_cast<uint32_t>(buf[1201]) << 8)  |
                        static_cast<uint32_t>(buf[1200]);

    int index = 0;
    float azimuth_diff = 20.0;//?
    float azimuth = 0;
    package_angle_ = *((unsigned short*)(buf + index + block_offset));
    for (int i = 0; i < block_num; ++i)
    {
        // Calculate difference between current and next block's azimuth angle.
        azimuth = *((unsigned short*)(buf + index + block_offset)) ; // 转换为unsigned short类型的指针后读取其指向的值

        if (i < (block_num - 1))
        {
            float next_azimuth = *((unsigned short*)(buf + index + block_size + block_offset));

            float tmp_azimuth_diff = next_azimuth - azimuth;

            if(tmp_azimuth_diff > 0) //?7
                azimuth_diff = tmp_azimuth_diff;
            else
                azimuth_diff = tmp_azimuth_diff + 36000;
        }

        float block_duration = azimuth_diff;
        
        // update block data
        blocks_.emplace_back(new BlockData());
        blocks_.back()->set_angle(azimuth);
        blocks_.back()->set_block_duration(block_duration);
        blocks_.back()->Load(buf + index + block_offset + 2 , unit_num);

        index += block_size;
    }

    // time_ = rosTimeFromGpsTimestamp(buf + 1200); 
    // TODO: 临时添加为系统时间，最终应为根据对应的block解算的gps时间. 20231219.gongjie
    // sys_sec_ = get_current_time_in_seconds();
}


int TM32DataParser::Init(const base::DeviceConfig& config) {

    cfg_ = config;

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
                std::cerr << "[TM32DataParser] Error: Unable to open log file at " << log_file_path_ << std::endl;
            }
        }
    }

   // std::cout << "[TM32DataParser] Init, lidar type: " << int(cfg_.lidar_type) << std::endl;    

    if (cfg_.cut_angle > 0.0) {
        cfg_.cut_angle = int((360.0 + cfg_.cut_angle) * 100) % 36000;
    }

    if (cfg_.min_angle<0 || cfg_.min_angle > 360 || cfg_.max_angle<0||cfg_.min_angle>360||cfg_.min_angle == cfg_.max_angle)
    {
        //avoid returning empty cloud if min_angle = max_angle
        cfg_.min_angle = 0;
        cfg_.max_angle = 36000;
    }else{
        cfg_.min_angle  = cfg_.min_angle *100 ;
        cfg_.max_angle = cfg_.max_angle * 100 ;
    }

    std::cout << "minangle: " << cfg_.min_angle << " maxangle: " << cfg_.max_angle <<std::endl;
    std::cout << "cfg_.cut_angle: " << cfg_.cut_angle << std::endl;

    int num_lasers = 32;
    calibration_.laser_corrections.clear();
    calibration_.num_lasers = num_lasers;
    calibration_.distance_resolution_m = 0.0025;
    calibration_.laser_corrections.resize(num_lasers);
    for (int i = 0; i < num_lasers; i++) {
        calibration_.laser_corrections[i].laser_ring = i;
    }

    // Set up cached values for sin and cos of all the possible headings
    for (size_t rot_index = 0; rot_index < ROTATION_MAX_UNITS; ++rot_index) 
    {
        float rotation = (ROTATION_RESOLUTION * rot_index) * M_PI / 180.0;
        cos_rot_table_[rot_index] = cosf(rotation);
        sin_rot_table_[rot_index] = sinf(rotation);
    }

    // For points level time calculation
    pkt_duration_ = TM32_SINGLE_FIRING * 32.0 * 12;
    block_duration_ = TM32_SINGLE_FIRING * 32.0;
    single_point_duration_ = TM32_SINGLE_FIRING;

    gps_status_ = false;

    // Dinose 
    if (cfg_.denoise_enable) {
        denoise_.reset(new TM32Denoise());
        denoise_->setTargetLines(cfg_.denoise_line);
        denoise_->setDenoisThreshold(cfg_.denoise_threshold);
    }

    imu_param_ = imu::ImuParamGet(0.0); // 轴偏转 270 度（根据实际安装调整）

    return 0;
}


void TM32DataParser::collectPoints(const std::shared_ptr<PackageData>& package, const BlockData& block, const double& block_start_time)
{

    float azimuth = block.angle() ;
    float block_duration = block.block_duration();
    float x, y, z, intensity;    
    
    // skip this block, not in the interesting defined area (min_angle < area < max_angle)
    bool invalid_azimuth_range = true;
    if ((azimuth >= cfg_.min_angle && azimuth <= cfg_.max_angle && cfg_.min_angle < cfg_.max_angle)
        || (cfg_.min_angle > cfg_.max_angle && (azimuth <= cfg_.max_angle || azimuth >= cfg_.min_angle)))
    {
    // std::cout << "azimuth:" << azimuth << std::endl;
        invalid_azimuth_range = false;
    }
    if (invalid_azimuth_range) { return; }

    static std::vector<base::TimooPoint> last_block_points;
    std::vector<base::TimooPoint> block_points;
    std::vector<bool> last_block_status;
    last_block_status.resize(TM32_SCANS_PER_FIRING);

    float odd_azimuth = azimuth;
    // float even_azimuth = azimuth + azimuth_diff_two_planes_;
    float even_azimuth = azimuth;
     
    // From block buffer to PCL points
    for (int w = 0; w < TM32_SCANS_PER_FIRING; ++w)
    {
        // points_buffer_
        block_points.emplace_back();

        auto& unit = block.units()[w];
        auto& point = block_points.back(); 

        timoo_pointcloud::tm32::LaserCorrection &corrections = calibration_.laser_corrections[w];
 
        /*condition added to avoid calculating points which are not
          in the interesting defined area (min_angle < area < max_angle)*/
        if(corrections.laser_ring % 2 == 0 )
        {
           azimuth = even_azimuth;  
        //printf("=====%d\n",azm);
        }else
        {
           azimuth = odd_azimuth;
        }

        float distance = unit.dist * 0.01f * cfg_.distance_resolution; 

        if (denoise_) {
            last_block_status[w] = denoise_->filter(corrections.laser_ring, distance);
            // if(distance > 1.1){
            //     last_block_status[w] = false;
            // }
        }


        if (unit.dist == 0 || distance > cfg_.max_distance || distance < cfg_.min_distance)
        {
            setNaN(point);
            point.ring_id = TM32_CHANNEL_MAP[corrections.laser_ring];
            point.time = block_start_time + w * single_point_duration_ * 1e-3;
        }
        else
        {
            /** correct for the laser rotation as a function of timing during the firings **/
            float azimuth_corrected_f = azimuth + block_duration * (w * TM32_SINGLE_FIRING) / TM32_BLOCK_TDURATION;
            int azimuth_corrected = ((int)round(azimuth_corrected_f)+36000) % 36000;
        
            // convert polar coordinates to Euclidean XYZ 
            // float distance = unit.dist * calibration_.distance_resolution_m; 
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
            float focal_offset = 256 
                                * (1 - corrections.focal_distance / 13100) 
                                * (1 - corrections.focal_distance / 13100);
            float focal_slope = corrections.focal_slope;
            intensity += focal_slope * (std::abs(focal_offset - 256 * 
                SQR(1 - static_cast<float>(unit.dist)/65535)));
            intensity = (intensity < min_intensity) ? min_intensity : intensity;
            intensity = (intensity > max_intensity) ? max_intensity : intensity;


            /** Timestamp Calculation */
            double time = block_start_time + w * single_point_duration_ * 1e-3;

            /** Use standard ROS coordinate system (right-hand rule) */
            point.x = y;
            point.y = -x;
            point.z = z;
            point.intensity = intensity;
            point.distance = distance;
            point.azimuth = azimuth_corrected;
            point.ring_id = TM32_CHANNEL_MAP[corrections.laser_ring];
            point.time = time; // 绝对时间，注意：偏移时间不能在此处修改，此处只能拿到packet时间，拿不到frame时间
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
        for (int k = 0; k < TM32_SCANS_PER_FIRING; ++k) {
            pkt_data_->points.emplace_back(last_block_points[ TM32_CHANNEL_MAP[k] ]);
        }
    } else {
        pkt_data_->points.insert(pkt_data_->points.end(), last_block_points.begin(), last_block_points.end());
    }

    last_block_points = block_points;
}


void TM32DataParser::setFrameStartInfo(const double& timestamp)
{
    pkt_data_ = std::make_shared<base::TimooPacketData>();
    pkt_data_->points.reserve(33800);
    pkt_data_->is_last_packet = false;
    pkt_data_->timestamp = timestamp;
}


void TM32DataParser::setFrameEndInfo(const double& timestamp) 
{
    // if (pkt_data_->points.empty()) { return; }
    pkt_data_->is_last_packet = true;
    pkt_data_->cut_point_index = pkt_data_->points.size();    
    pkt_data_->cut_point_time = timestamp;
}

void TM32DataParser::correctTimestamp(const base::Time& cur_pkt_time) 
{
    if (is_first_pkt_) {
        last_packet_time_ = cur_pkt_time;
        is_first_pkt_ = false;
        return;
    }

    pkt_duration_ = (cur_pkt_time - last_packet_time_).toSec() * 1000.0 - 0.001;  // for precision, convert to milli second
    block_duration_ = pkt_duration_ / 12.0;
    single_point_duration_ = block_duration_ / 32.0;
}


// 获取当前时间（微秒）- 修正版本，返回相对于小时的微秒数
int64_t getCurrentMicroseconds() {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    
    // 计算总微秒数
    int64_t total_microseconds = ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
    
    // 转换为相对于小时的微秒数（与GPS时间格式一致）
    int64_t hour_microseconds = total_microseconds % 3600000000LL; // 一小时 = 3600秒 = 3600000000微秒
    
    return hour_microseconds;
}

// 异或压缩
static std::string xorCompress(const std::string& data, char key = 0x7A) {
    std::string out = data;
    for (auto& c : out) c ^= key;
    return out;
}


// 使用预先获取的时间戳进行检测
inline void checkTimeDifferenceWithTime(uint32_t timestamp) {
    
    // 定义静态变量记录上一次检测的时间，防止过于频繁的检测
    static int64_t last_check_time = 0;
    
    // 立即获取当前时间
    int64_t currentTime = getCurrentMicroseconds();
    
    // 如果距离上次检测时间小于200微秒，跳过本次检测
    if (last_check_time != 0) {
        int64_t time_gap = currentTime - last_check_time;
        if (time_gap < 600) {
            return; // 跳过检测，避免过于频繁
        }
    }
    
    // 更新上次检测时间
    last_check_time = currentTime;
    
    uint32_t timestamp_sec_down = (timestamp % 1000000 / 1000) * 1000 + (timestamp % 1000);
    if(timestamp_sec_down > 1000000)
    {
        std::cout << "[InputUDP] Invalid GPS timestamp, skipping time difference check." << timestamp_sec_down << std::endl;
        return;
    }
    else
    {
         uint32_t timestamp_mod = timestamp % 1000000;
         uint32_t currentTime_mod = currentTime % 1000000;
    
    int diff = abs(static_cast<int>(timestamp_mod) - static_cast<int>(currentTime_mod));
    
    // 简化：只有在实际需要时才保留环绕处理
    bool isTimeCircle = false;
    if (diff > 700000) {
        diff = 1000000 - diff;
        isTimeCircle = true;
    }

    if(diff > 100000) {
    // 格式化时间输出（参考datetest_825.cpp格式）
    std::string gps_time = std::to_string(timestamp / 60000000) + ":" + 
                            std::to_string(timestamp % 60000000 / 1000000) + ":" + 
                            std::to_string(timestamp % 1000000 / 1000) + ":" + 
                            std::to_string(timestamp % 1000);

    std::string current_time = std::to_string(currentTime / 60000000) + ":" +
                               std::to_string(currentTime % 60000000 / 1000000) + ":" +
                               std::to_string(currentTime % 1000000 / 1000) + ":" +
                               std::to_string(currentTime % 1000);

    std::cout << "[TM32Parser] Time difference detected!" << std::endl;
    std::cout << "GPS time: " << gps_time << " | Local time: " << current_time << std::endl;
    std::cout << "GPS(mod): " << timestamp_mod << " | Local(mod): " << currentTime_mod
              << " | Diff: " << diff << " μs" << std::endl;
    std::cout << "-----------------------------------------------------------" << std::endl;
    }
    }
   
}

inline base::Time getLidarSystemTime(double system_time_sec, uint32_t timestamp) {
    static const int HOUR_TO_SEC = 3600;
    base::Time stamp;
    uint32_t time_hour = (int)floor(system_time_sec) / HOUR_TO_SEC;

    stamp = base::Time((time_hour * HOUR_TO_SEC) + ((timestamp) / 1000000.0),
                                ((timestamp) % 1000000) * 1000); 

    return stamp;
}

base::Time TM32DataParser::extractPacketTime(const RawDataPtr raw_data) {

    // nano second, from latest hour
    uint32_t timestamp = ((uint8_t)raw_data->d[1203] << 24) | ((uint8_t)raw_data->d[1202] << 16) | 
                         ((uint8_t)raw_data->d[1201] << 8) | (uint8_t)raw_data->d[1200]; 
    
    double system_time_sec = raw_data->time.toSec();
    
    // 使用接收时立即获取的时间戳进行检测
    //checkTimeDifferenceWithTime(timestamp);

    return getLidarSystemTime(system_time_sec, timestamp);
}


void TM32DataParser::writeLogLine(const std::string& line) {
    if (log_file_path_.empty()) {
        return;
    }

    std::lock_guard<std::mutex> lock(log_mutex_);
    if (!log_file_.is_open()) {
        std::cerr << "[TM32DataParser] Error: Unable to open log file at " << log_file_path_ << std::endl;
        return;
    }
    
    std::string log_str = "[" + currentSystemTimeString() + "] " + line;
    std::string compressed = xorCompress(log_str);
    log_file_ << compressed << std::endl;
}


void TM32DataParser::checkLidarStatus(const uint32_t& debug_timestamp, const double& packet_angle) {

    if (!cfg_.debug_mode) {
        return;
    }   

    // 检测时间差过大或过小的情况，可能是GPS时间异常
    // TM32 的 debug timestamp 是“小时内微秒”，每小时会从 0 重新开始。
    // 这里使用按 1 小时回绕的前向差值，避免 3599999905 -> 581 被误判为超大异常。
    constexpr uint32_t kTimestampWrapUs = 3600000000U;
    uint32_t time_diff_threshold = 800; // 32线，packet时间戳差异大概为660微秒，设置800微秒的阈值来检测异常
    bool has_status_issue = false;
    uint32_t time_diff = 0;
    if (!is_first_pkt_) {
        if (debug_timestamp >= last_debug_timestamp_) {
            time_diff = debug_timestamp - last_debug_timestamp_;
        } else {
            time_diff = (kTimestampWrapUs - last_debug_timestamp_) + debug_timestamp;
        }
        if (time_diff > time_diff_threshold) {
            has_status_issue = true;
            std::cout << "[TM32DataParser] Warning: Time difference between packets is " << time_diff 
                      << " nanoseconds, which exceeds the threshold of " << time_diff_threshold << " nanoseconds." << std::endl;
        }
    }

    // 检测角度异常的情况，可能是数据异常
    double angle_diff_threshold = 300; // 32线，packet角度差异大概为2.4度，设置3.0度的阈值来检测异常
    if (!is_first_pkt_) {
        double angle_diff = std::abs(packet_angle - last_packet_angle_);
        // 角度是[0, 36000)循环值，跨圈时取最小环形差值，避免35999->0误报。
        if (angle_diff > 18000.0) {
            angle_diff = 36000.0 - angle_diff;
        }
        if (angle_diff > angle_diff_threshold) {
            has_status_issue = true;
            std::cout << "[TM32DataParser] Warning: Angle difference between packets is " << angle_diff 
                      << " hundredths of degree, which exceeds the threshold of " << angle_diff_threshold << " hundredths of degree." << std::endl;
        }
    }

    if (has_status_issue) {
        triggerSyncAbnormalLogging();
    }

    const bool should_log = has_status_issue;
    if (!should_log) {
        return;
    }

    std::ostringstream log_line;
    log_line << std::fixed << std::setprecision(6) << "-------------------------------------\n current time: "
             << debug_timestamp << ",  last time:" << last_debug_timestamp_ << ", \n current angle:"<< packet_angle << ", last angle:" << last_packet_angle_ << ", \n time diff: "
             << ((is_first_pkt_) ? "N/A" : std::to_string(time_diff)) << ", angle diff:"
             << ((is_first_pkt_) ? "N/A" : std::to_string(std::abs(packet_angle - last_packet_angle_)));
    writeLogLine(log_line.str());

}


int TM32DataParser::packetDataParse(const RawDataPtr raw_data)
{
    // Get package data
    auto package = std::make_shared<PackageData>();

    base::Time packet_time = raw_data->time;
    if (cfg_.use_gps_clock && gps_status_) {
        // packet_time 更新为gps/ntp时间
        packet_time = extractPacketTime(raw_data);
        package->set_unix_sec(packet_time);
    } else {
        package->set_sys_sec(raw_data->time);
    }

    package->Load(raw_data->d.data());
    
    // Set frame start info
    setFrameStartInfo(packet_time.toSec());

    // Correct timestamp, for network transmission delay
    correctTimestamp(packet_time);

    // Parse package data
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

        // Collect points from block
        collectPoints(package, *block, block_start_time);
        block_start_time += block_duration_ * 1e-3;
        
        // Record last info
        last_angle_ = block->angle();
    }

    checkLidarStatus(package->debug_timestamp(), package->package_angle());

    // Record last info
    last_packet_time_ = packet_time;
    last_debug_timestamp_ = package->debug_timestamp();
    last_packet_angle_ = package->package_angle();
    // std::cout << "[TM32DataParser] packet time: " << packet_time.sec << "." << packet_time.nsec 
    //           << ", point num: " << pkt_data_->points.size() << std::endl;
    
    return 0;
}

int TM32DataParser::imuparse(const RawDataPtr raw_data)
{
    uint32_t time = (raw_data->d[8] << 24) + (raw_data->d[9] << 16) + (raw_data->d[10] << 8) + raw_data->d[11];
    int16_t Accel_x = (raw_data->d[12] << 8) + raw_data->d[13];
    int16_t Accel_y = (raw_data->d[14] << 8) + raw_data->d[15];
    int16_t Accel_z = (raw_data->d[16] << 8) + raw_data->d[17];

    int16_t Gyro_x = (raw_data->d[18] << 8) + raw_data->d[19];
    int16_t Gyro_y = (raw_data->d[20] << 8) + raw_data->d[21];
    int16_t Gyro_z = (raw_data->d[22] << 8) + raw_data->d[23];

    // tempertaure
    int16_t temperature = (raw_data->d[24] << 8) + raw_data->d[25];
    temperature = temperature / 32;
    if (temperature > 1023) {
        temperature = temperature - 2048;
    }
    temperature = temperature * 0.125 + 23;

    // 假设加速度计量程为 ±6g，灵敏度为 5460 LSB/g
    static const float accel_scale = 9.8 / 5460.0f; // 转换为 m/s²
    
    // 假设陀螺仪量程为 ±1000 dps，灵敏度为 32.8 LSB/dps
    static const float gyro_scale = (M_PI / 180.0f) * 1000.0f / 32800.0f; // 转换为 rad/s

    // 温度补偿
    // 计算温度引起的漂移
    static float accel_TCO_x = 0.0002;
    static float gyro_TCO_x = 0.015;
    static float reference_temp = 40;
    // float accel_offset_drift = accel_TCO_x * (temperature - reference_temp);
    // float gyro_offset_drift = gyro_TCO_x * (temperature - reference_temp);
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

            // pkt_data_->timestamp = imu_time.toSec();
            // pkt_data_->imu_data.time = imu_time.toSec();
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
void TM32DataParser::checkGPSStatus(const RawDataPtr raw_data) {
    if (raw_data->d[1000] == 0xaa && raw_data->d[1001] == 0x55) {
        gps_status_ = true;
    } else {
        gps_status_ = false; // 严格来说55 AA才为异常，此处将其它所有情况都判断为异常
    }
}

int TM32DataParser::statusDataParse(const RawDataPtr raw_data)
{
    // Check gps status, through every DIFOP packet
    checkGPSStatus(raw_data);

    if (cfg_.debug_mode) {
        // "高位在前， 低位在后， 大端模式"
        // 32路激光器工作状态	810	4	
        // 上板和下板传输是否正常	814	4	
        // 实际转速	818	2	
        // 转速均匀度	820	4	
        // 温度	824	2	

        const unsigned char* data = raw_data->d.data();
        const uint32_t laser_work_status = readBigEndianU32(data + 810);
        const uint32_t board_link_status = readBigEndianU32(data + 814);
        const uint16_t actual_speed = readBigEndianU16(data + 818);
        const uint32_t speed_uniformity = readBigEndianU32(data + 820);
        const int16_t temperature = static_cast<int16_t>(readBigEndianU16(data + 824));

        const bool laser_work_ok = (laser_work_status == 0);
        const bool board_link_ok = (board_link_status == 0);
        const bool speed_ok = (actual_speed > 0 && actual_speed < 3000);
        const bool speed_uniformity_ok = (speed_uniformity <= 1000);
        const bool temperature_ok = (temperature >= -40 && temperature <= 125);

        // const bool has_status_issue =
        //     !laser_work_ok || !board_link_ok || !speed_ok || !speed_uniformity_ok || !temperature_ok;
        const bool has_status_issue =
            !laser_work_ok || !board_link_ok || !speed_uniformity_ok;

        if (has_status_issue) {
            triggerSyncAbnormalLogging();
        }

        const bool should_log_status = has_status_issue || consumeSyncAbnormalLogFrame();

        if (should_log_status) {
            std::ostringstream log_line;
            log_line << "[TM32DataParser] status packet abnormal"
                     << ", \n gps_status=" << (gps_status_ ? "OK" : "NOT_OK")
                     << ", \n laser_work_status=" << bytesToHexString(data + 810, 4)
                     << ", \n board_link_status=" << bytesToHexString(data + 814, 4)
                     << ", \n actual_speed=" << actual_speed
                     << ", \n speed_uniformity=" << speed_uniformity
                     << ", \n temperature=" << temperature - 45;
            writeLogLine(log_line.str());
        }
    }   

    if (calibrate_updated_) { return 0; }

    vertical_angle_list_.resize(32);
    for(int i = 0; i < 32; i++)
    {
        Float4Byte float4byte;
        for(int j = 0 ; j < 4 ; j++) 
        {
            float4byte.bytes[j] = raw_data->d[834 + 4*i + j];
        }

        //对垂直角度的有效性判断
        if(float4byte.value >= -18 + i && float4byte.value <= -14 + i)
        {
            vertical_angle_list_[TM32_CHANNEL_MAP[i]] = float4byte.value;  //校准参数无误，则读取实际校准值
        }
        else
        {
			vertical_angle_list_[TM32_CHANNEL_MAP[i]] = TM32_CHANNEL_TO_ANGLE_VALUE[i];   //校准参数有问题，则按照默认值
        }
    }

    // Update calibration params
    for(int i = 0; i < 32; i++){
      timoo_pointcloud::tm32::LaserCorrection &corrections = calibration_.laser_corrections[i];
      std::cout << "[TM32DataParser] laser " << i << " vertical angle: " << vertical_angle_list_[i] << std::endl;
      calibration_.laser_corrections[i].vert_correction = vertical_angle_list_[i] * M_PI /180;
      calibration_.laser_corrections[i].cos_vert_correction = cosf(calibration_.laser_corrections[i].vert_correction);
      calibration_.laser_corrections[i].sin_vert_correction = sinf(calibration_.laser_corrections[i].vert_correction);
      calibration_.laser_corrections[i].cos_rot_correction = cosf(0.0);
      calibration_.laser_corrections[i].sin_rot_correction = sinf(0.0);
    }

    // azimuth_diff_two_planes_ = (raw_data->d[1014] << 8) +  raw_data->d[1013];

    calibrate_updated_ = true;

    return 0;
}

void TM32DataParser::printVerticalCalibWarning() {
    // 获取当前时间
    auto now = std::chrono::steady_clock::now();
    // 计算与上次打印的时间差（秒）
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
        now - last_vertical_calib_warning_time_
    ).count();
    
    // 如果超过1秒或首次打印，则输出提示
    if (elapsed >= 1) {
        std::cout << "[TM16DataParser] vertical angle calibration not update, please check status packet!" << std::endl;
        last_vertical_calib_warning_time_ = now;  // 更新最后打印时间
    }
}

int TM32DataParser::parse(const RawDataPtr raw_data) {
    if (raw_data->type == DataType::STATUS) {
        return statusDataParse(raw_data);
    } else if (raw_data->type == DataType::PACKET) {
        
        if (!calibrate_updated_) {
            printVerticalCalibWarning();
        }

        return packetDataParse(raw_data);
    } else if(raw_data->type == DataType::IMU) {
        return imuparse(raw_data);
    }  else {
        return -1;
    }

    return 0;
}

TM32DataParser::~TM32DataParser() {
    std::lock_guard<std::mutex> lock(log_mutex_);
    if (log_file_.is_open()) {
        log_file_.close();
    }
}


}

}

}
