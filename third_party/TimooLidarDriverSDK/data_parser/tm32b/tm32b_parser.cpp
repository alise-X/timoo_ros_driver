#include "tm32b_parser.h"
#include <iostream>
#include <limits>
#include <cstring>

namespace timoo {
namespace driver {
namespace tm32b {

#pragma pack(push, 1)
struct TM32Channel{
    uint16_t distance; // in mm
    uint8_t intensity;  
    uint8_t reserved;
};

struct TM32bBlock {
    uint16_t azimuth; // in 0.01 degree
    TM32Channel channels[32];

};

struct TM32bPacket {
    uint16_t header; // 0xFFEE
    uint8_t ChannelNum; // 0x20
    uint8_t ReturnMode;
    uint8_t BlockNum; // 0x0C
    TM32bBlock blocks[12];
    uint8_t tail[60];
};
#pragma pack(pop)

// read little-endian helpers
static inline uint16_t read_u16_le(const std::vector<u_char>& d, size_t idx) {
    return static_cast<uint16_t>(static_cast<uint8_t>(d[idx]) | (static_cast<uint16_t>(static_cast<uint8_t>(d[idx+1])) << 8));
}
static inline uint32_t read_u32_le(const std::vector<u_char>& d, size_t idx) {
    return static_cast<uint32_t>(static_cast<uint8_t>(d[idx])) |
           (static_cast<uint32_t>(static_cast<uint8_t>(d[idx+1])) << 8) |
           (static_cast<uint32_t>(static_cast<uint8_t>(d[idx+2])) << 16) |
           (static_cast<uint32_t>(static_cast<uint8_t>(d[idx+3])) << 24);
}

inline uint16_t readBeU16(const uint8_t* p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) |
                                 static_cast<uint16_t>(p[1]));
}

inline uint16_t readLeU16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) |
           (static_cast<uint16_t>(p[1]) << 8);
}

inline int16_t readLeI16(const uint8_t* p) {
    return static_cast<int16_t>(readLeU16(p));
}

inline uint32_t readLeU32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

inline int32_t readLeI32(const uint8_t* p) {
    return static_cast<int32_t>(readLeU32(p));
}

// IMU 独立报文协议（手册 V2.0.5）：
// [0..1]  帧头 FF AA
// [2..3]  帧长（大端）
// [28..31] 秒时间（uint32 小端）
// [32..35] 纳秒时间（uint32 小端）
// [40..63] Acc/Gyro 六轴（int32 小端）
// [70..71] 帧尾 EE EE
inline bool parseImuTailVlt3(
    const RawDataPtr& raw_data,
    double& time_sec,
    float& ax_mps2, float& ay_mps2, float& az_mps2,
    float& gx_rps,  float& gy_rps,  float& gz_rps,
    float& temperature,
    uint8_t& gps_sat_state, uint8_t& gps_power_fail, uint8_t& gps_work_ok)
{
    const auto& d = raw_data->d;
    constexpr size_t kImuFrameMinSize = 72;
    if (d.size() < kImuFrameMinSize) {
        return false;
    }

    if (static_cast<uint8_t>(d[0]) != 0xff || static_cast<uint8_t>(d[1]) != 0xaa) {
        return false;
    }

    const uint8_t* frame_ptr = reinterpret_cast<const uint8_t*>(d.data());
    const uint16_t frame_len = readBeU16(frame_ptr + 2);

    if (static_cast<uint8_t>(d[70]) != 0xee || static_cast<uint8_t>(d[71]) != 0xee) {
        return false;
    }
    // std::cout << "[TM32bDataParser] Parsing IMU data, raw size: " << d.size() << std::endl;


    const int32_t imu_sec = readLeI32(frame_ptr + 28);
    const int32_t imu_nsec = readLeI32(frame_ptr + 32);
    if (imu_nsec < 0 || imu_nsec >= 1000000000) {
        return false;
    }
    time_sec = static_cast<double>(imu_sec) + static_cast<double>(imu_nsec) * 1e-9;
    // std::cout<< "[TM32bDataParser] Parsed IMU time: " << std::to_string(time_sec) << " sec" << std::endl;

    // 厂家时间戳布局不包含旧 ts_word 的 GPS 位域，置为未知默认值
    gps_sat_state = 0;
    gps_power_fail = 0;
    gps_work_ok = 0;

    // IMU 原始值（int32 LE）
    const int32_t acc_x_raw  = readLeI32(frame_ptr + 40);
    const int32_t acc_y_raw  = readLeI32(frame_ptr + 44);
    const int32_t acc_z_raw  = readLeI32(frame_ptr + 48);
    const int32_t gyro_x_raw = readLeI32(frame_ptr + 52);
    const int32_t gyro_y_raw = readLeI32(frame_ptr + 56);
    const int32_t gyro_z_raw = readLeI32(frame_ptr + 60);

    // 文档系数：
    // Acc: raw * (0.001 mg) -> g -> m/s^2
    // Gyro: raw * (0.001 deg/s) -> rad/s
    constexpr float kG = 9.81f;
    constexpr float kPi = 3.14159265358979323846f;

    ax_mps2 = static_cast<float>(acc_x_raw) * 1e-6f * kG;
    ay_mps2 = static_cast<float>(acc_y_raw) * 1e-6f * kG;
    az_mps2 = static_cast<float>(acc_z_raw) * 1e-6f * kG;

    gx_rps = static_cast<float>(gyro_x_raw) * 1e-3f * (kPi / 180.0f);
    gy_rps = static_cast<float>(gyro_y_raw) * 1e-3f * (kPi / 180.0f);
    gz_rps = static_cast<float>(gyro_z_raw) * 1e-3f * (kPi / 180.0f);

    // 该包尾协议里没有温度字段
    temperature = std::numeric_limits<float>::quiet_NaN();

    return true;
}

int TM32bDataParser::Init(const base::DeviceConfig& config)
{
    cfg_ = config;

    // Load default vertical angles (Table 1.2 from manual)
    const float v_angles[32] = {
        49.90f, 47.73f, 45.76f, 43.78f, 42.00f, 40.00f, 38.00f, 36.00f,
        34.00f, 32.00f, 30.00f, 28.00f, 26.00f, 24.00f, 22.00f, 20.00f,
        18.00f, 16.00f, 14.00f, 12.00f, 10.00f, 8.00f, 6.00f, 4.00f,
        2.00f, 0.00f, -2.00f, -4.00f, -5.77f, -7.75f, -9.72f, -11.89f
    };

    const float h_offsets[32] = {
        -1.75f, 3.64f, -1.54f, 3.38f, -1.46f, 3.09f, -1.43f, 2.82f,
        -1.43f, 2.61f, -1.42f, 2.40f, -1.43f, 2.34f, -1.39f, 2.27f,
        -1.35f, 2.24f, -1.32f, 2.21f, -1.28f, 2.22f, -1.21f, 2.26f,
        -1.15f, 2.33f, -1.10f, 2.41f, -1.08f, 2.48f, -1.13f, 2.51f
    };

    vertical_angles_deg_.assign(v_angles, v_angles + 32);
    horizontal_offsets_deg_.assign(h_offsets, h_offsets + 32);
    calibration_loaded_ = true;

    // For points level time calculation
    pkt_duration_ = TM32_SINGLE_FIRING * 32.0 * 10;
    block_duration_ = TM32_SINGLE_FIRING * 32.0;
    single_point_duration_ = TM32_SINGLE_FIRING;


    imu_param_ = imu::ImuParamGet(180.0); // 轴偏转 270 度（根据实际安装调整）

    return 0;
}

int TM32bDataParser::parse(const RawDataPtr raw_data)
{
    if (!raw_data) return -1;

    if (raw_data->type == DataType::STATUS) {
        return statusDataParse(raw_data);
    } else if (raw_data->d.size() >= 2 &&
               static_cast<uint8_t>(raw_data->d[0]) == 0xff &&
               static_cast<uint8_t>(raw_data->d[1]) == 0xaa) {
        return IMUDataParse(raw_data);
    } else if (raw_data->type == DataType::PACKET) {
        return packetDataParse(raw_data);
    } 

    return -1;
}


int TM32bDataParser::IMUDataParse(const RawDataPtr raw_data) {
    pkt_data_ = std::make_shared<base::TimooPacketData>();

    double imu_time = 0.0;
    float a_x = 0.0f, a_y = 0.0f, a_z = 0.0f;
    float g_x = 0.0f, g_y = 0.0f, g_z = 0.0f;
    float temperature = 0.0f;
    uint8_t gps_sat_state = 0, gps_power_fail = 0, gps_work_ok = 0;

    if (parseImuTailVlt3(raw_data, imu_time, a_x, a_y, a_z, g_x, g_y, g_z,
                         temperature, gps_sat_state, gps_power_fail, gps_work_ok))
    {
        pkt_data_->timestamp = raw_data->time.toSec();;
        pkt_data_->imu_data.time = raw_data->time.toSec();;
        pkt_data_->imu_data.temperature = temperature;

        bool imu_ready = imu_param_.imuGet(g_x, g_y, g_z, a_x, a_y, a_z, imu_time, true);

        if (imu_ready) {
            auto &imu=imu_param_.imu_result_;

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
        }
    } else {
        pkt_data_ = nullptr;
    }

    return 0;
}

int TM32bDataParser::packetDataParse(const RawDataPtr raw_data)
{
    if((u_char)raw_data->d[0] != 0xff || (u_char)raw_data->d[1] != 0xdd){
        return 1;
    }

    static int upd_num = 0;
    static float last_angle = 0.0f;
    TM32bPacket pkt;

    pkt_data_ = std::make_shared<base::TimooPacketData>();
    pkt_data_->points.reserve(33800);
    pkt_data_->is_last_packet = false;
    pkt_data_->timestamp = raw_data->time.toSec();

    auto packet_time = raw_data->time;

    correctTimestamp(packet_time);
    
    std::memcpy(&pkt, raw_data->d.data(), sizeof(TM32bPacket));
    float angle;
    double block_start_time = packet_time.toSec() - pkt_duration_*1e-3;
    for(int i =0 ;i < 10 ;i++){
        for(int j = 0 ; j < 32 ;j++){
            
            uint32_t distance = pkt.blocks[i].channels[j].distance;
            if(distance == 0) { continue; }
            
            angle = pkt.blocks[i].azimuth / 100.0f;
            angle = angle < 360 ? angle : angle - 360;
            angle = angle - horizontal_offsets_deg_[j];
            uint8_t intensity = pkt.blocks[i].channels[j].intensity;

            base::TimooPoint point;
            float x = distance * 0.004 * cosf(angle * M_PI / 180.0f) * cosf(vertical_angles_deg_[j] * M_PI / 180.0f);
            float y = distance * 0.004 * sinf(angle * M_PI / 180.0f) * cosf(vertical_angles_deg_[j] * M_PI / 180.0f);
            float z = distance * 0.004 * sinf(vertical_angles_deg_[j] * M_PI / 180.0f);
            point.x = x;
            point.y = -y;
            point.z = z;
            point.intensity = intensity;
            point.distance = distance * 0.004;
            point.azimuth = angle;
            point.ring_id = j;
            point.time = block_start_time + j * single_point_duration_*1e-3;

            pkt_data_->points.push_back(point);
        }

        block_start_time += block_duration_*1e-3;

        if(last_angle > angle + 0.5){
            // one rotation completed
            //std::cout << "frame ------ " << std::endl;
            pkt_data_->is_last_packet = true;
            pkt_data_->cut_point_index = static_cast<int>(pkt_data_->points.size());
            pkt_data_->cut_point_time = raw_data->time.toSec();
        }
        //std::cout << "angle == " << angle << "     azimuth " << pkt.blocks[i].azimuth << std::endl;
        last_angle = angle;
    }

    return 0;
}

int TM32bDataParser::statusDataParse(const RawDataPtr raw_data)
{

    // In a more complete implementation, DIFOP/status packets would update
    // calibration and timing flags. For now, we keep defaults loaded in Init().
    return 0;
}

void TM32bDataParser::correctTimestamp(const base::Time& cur_pkt_time)
{
    if (is_first_pkt_) {
        last_packet_time_ = cur_pkt_time;
        is_first_pkt_ = false;
        return;
    }

    pkt_duration_ = (cur_pkt_time - last_packet_time_).toSec() * 1000.0 - 0.000001;  // for precision, convert to milli second
    block_duration_ = pkt_duration_ / 10.0;
    single_point_duration_ = block_duration_ / 32.0;

    last_packet_time_ = cur_pkt_time;
}

void TM32bDataParser::collectPoints()
{
}

} // namespace tm32b
} // namespace driver
} // namespace timoo
