#pragma once
#include <vector>
#include <cstdint>
#include <string>
#include <cstring>
#include <algorithm>
#include <cmath>
#include "common/point_type.h"


// // ===================== XYZIRT 自定义PCL点定义（仅POINT_TYPE_XYZIRT生效） =====================
// #ifdef POINT_TYPE_XYZIRT
// #include <pcl/point_types.h>
// #include <pcl/point_cloud.h>
// #include <pcl/memory.h>

// struct TimooPointXYZIRT {
//   PCL_ADD_POINT4D;
//   float intensity;
//   std::uint16_t ring = 0;
//   float time = 0;
//   EIGEN_MAKE_ALIGNED_OPERATOR_NEW
// } EIGEN_ALIGN16;

// POINT_CLOUD_REGISTER_POINT_STRUCT(
//   TimooPointXYZIRT,
//   (float, x, x)
//   (float, y, y)
//   (float, z, z)
//   (float, intensity, intensity)
//   (std::uint16_t, ring, ring)
//   (float, time, time)
// )
// #endif

// ===================== ROS 消息类型别名 =====================
#if defined(USE_ROS1)
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
using PointCloud2Msg = sensor_msgs::PointCloud2;
using PointField = sensor_msgs::PointField;
#elif defined(USE_ROS2)
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
using PointCloud2Msg = sensor_msgs::msg::PointCloud2;
using PointField = sensor_msgs::msg::PointField;
#endif


// ===================== 内部通用转换实现 =====================
namespace timoo_convert {

inline void fill_xyzi_cloud2(const std::vector<timoo::driver::base::TimooPoint>& valid_points,
                             PointCloud2Msg& out_msg,
                             const std::string& frame_id)
{
    const uint32_t N = static_cast<uint32_t>(valid_points.size());
    // pcl::PointXYZI 标准布局: x/y/z(float) + intensity(float)
    const uint32_t point_step = 16;

    // 头部基础信息
    out_msg.header.frame_id = frame_id;
// #if defined(USE_ROS1)
//     out_msg.header.stamp = ros::Time::now();
// #elif defined(USE_ROS2)
//     out_msg.header.stamp = rclcpp::Clock().now();
//#endif
    out_msg.height = 1;
    out_msg.width = N;
    out_msg.is_bigendian = false;
    out_msg.is_dense = true;
    out_msg.point_step = point_step;
    out_msg.row_step = N * point_step;

    // 字段定义 严格匹配 pcl::PointXYZI
    out_msg.fields.clear();
    {
        PointField f;
        f.name = "x"; f.offset = 0; f.datatype = PointField::FLOAT32; f.count = 1;
        out_msg.fields.push_back(f);
    }
    {
        PointField f;
        f.name = "y"; f.offset = 4; f.datatype = PointField::FLOAT32; f.count = 1;
        out_msg.fields.push_back(f);
    }
    {
        PointField f;
        f.name = "z"; f.offset = 8; f.datatype = PointField::FLOAT32; f.count = 1;
        out_msg.fields.push_back(f);
    }
    {
        PointField f;
        f.name = "intensity"; f.offset = 12; f.datatype = PointField::FLOAT32; f.count = 1;
        out_msg.fields.push_back(f);
    }
    // 分配内存并填充
    out_msg.data.resize(out_msg.row_step);
    uint8_t* data_ptr = out_msg.data.data();
    for (uint32_t i = 0; i < N; ++i)
    {
        const auto& src = valid_points[i];
        uint8_t* pt = data_ptr + i * point_step;
        std::memcpy(pt + 0, &src.x, sizeof(float));
        std::memcpy(pt + 4, &src.y, sizeof(float));
        std::memcpy(pt + 8, &src.z, sizeof(float));
        float inten = static_cast<float>(src.intensity);
        std::memcpy(pt + 12, &inten, sizeof(float));
    }
}

#ifdef POINT_TYPE_XYZIRT
inline void fill_xyzirt_cloud2(const std::vector<timoo::driver::base::TimooPoint>& valid_points,
                               PointCloud2Msg& out_msg,
                               const std::string& frame_id)
{
    const uint32_t N = static_cast<uint32_t>(valid_points.size());
    // TimooPointXYZIRT 固定步长 24
    const uint32_t point_step = 24;

    out_msg.header.frame_id = frame_id;
#if defined(USE_ROS1)
    out_msg.header.stamp = ros::Time::now();
#elif defined(USE_ROS2)
    out_msg.header.stamp = rclcpp::Clock().now();
#endif
    out_msg.height = 1;
    out_msg.width = N;
    out_msg.is_bigendian = false;
    out_msg.is_dense = true;
    out_msg.point_step = point_step;
    out_msg.row_step = N * point_step;

    // 字段与 POINT_CLOUD_REGISTER_POINT_STRUCT 完全对齐
    out_msg.fields.clear();
    // x
    {PointField f; f.name="x";f.offset=0;f.datatype=PointField::FLOAT32;f.count=1;out_msg.fields.push_back(f);}
    // y
    {PointField f; f.name="y";f.offset=4;f.datatype=PointField::FLOAT32;f.count=1;out_msg.fields.push_back(f);}
    // z
    {PointField f; f.name="z";f.offset=8;f.datatype=PointField::FLOAT32;f.count=1;out_msg.fields.push_back(f);}
    // intensity float
    {PointField f; f.name="intensity";f.offset=12;f.datatype=PointField::FLOAT32;f.count=1;out_msg.fields.push_back(f);}
    // ring uint16
    {PointField f; f.name="ring";f.offset=16;f.datatype=PointField::UINT16;f.count=1;out_msg.fields.push_back(f);}
    // time float
    {PointField f; f.name="time";f.offset=18;f.datatype=PointField::FLOAT32;f.count=1;out_msg.fields.push_back(f);}

    out_msg.data.resize(out_msg.row_step);
    uint8_t* data_ptr = out_msg.data.data();
    for (uint32_t i = 0; i < N; ++i)
    {
        const auto& src = valid_points[i];
        uint8_t* pt = data_ptr + i * point_step;

        std::memcpy(pt + 0, &src.x, sizeof(float));
        std::memcpy(pt + 4, &src.y, sizeof(float));
        std::memcpy(pt + 8, &src.z, sizeof(float));

        float inten_f = static_cast<float>(src.intensity);
        std::memcpy(pt + 12, &inten_f, sizeof(float));

        uint16_t ring_u16 = static_cast<uint16_t>(std::max(0, std::min(src.ring_id, 65535)));
        std::memcpy(pt + 16, &ring_u16, sizeof(uint16_t));

        float time_f = static_cast<float>(src.time);
        std::memcpy(pt + 18, &time_f, sizeof(float));
    }
}
#endif

} // namespace timoo_convert

// ===================== 对外统一接口（替代 pcl::toROSMsg） =====================
inline void timooToROSMsg(const std::vector<timoo::driver::base::TimooPoint>& points,
                          PointCloud2Msg& msg,
                          const std::string& frame_id = "lidar",
                          bool remove_invalid_points = true)
{
    // 过滤有效点
    std::vector<timoo::driver::base::TimooPoint> valid;
    //std::size_t dropped = 0;
    valid.reserve(points.size());
    for (const auto& p : points)
    {
        if(remove_invalid_points){
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            //dropped++;
            continue;   }
        }
        valid.push_back(p);
    }

    // std::cout << "[timooToROSMsg] input points=" << points.size()
    //         << ", valid points=" << valid.size()
    //         << ", filtered out=" << dropped
    //         << std::endl;

#ifdef POINT_TYPE_XYZI
    timoo_convert::fill_xyzi_cloud2(valid, msg, frame_id);
#elif POINT_TYPE_XYZIRT
    timoo_convert::fill_xyzirt_cloud2(valid, msg, frame_id);
#endif
}