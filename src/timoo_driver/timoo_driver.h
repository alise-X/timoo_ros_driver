#pragma once
#include <memory>
#include <thread>
#include <mutex>
#include <string>
#include <atomic>
#include <vector>
#include <functional>

#include "common/device_config.h"
#include "common/point_type.h"
#include "interface/base_input.h"
#include "interface/base_parser.h"

namespace timoo {
namespace driver {

class TimooDriver
{

    typedef std::function<void(base::TimooPointCloudPtr)> FrameCloudCallBack;
    typedef std::function<void(base::TimooPointScanPtr)>  FrameScanCallBack;

public:

    explicit TimooDriver();
    ~TimooDriver();

    bool Init(base::DeviceConfig config);

    void Start();
    void Stop();

private:
    // Running func - Thread for data handling
    void dataHandlingFunc();

    // Running func - Thread for data getting
    void dataGettingFunc();
    
    void afterReadEnd();
    void afterReadFail();

    void collectPoints(base::TimooPacketDataPtr& pkt_data);

    // Input interface
    BaseInputPtr input_;

    // Data parser interface
    BaseParserPtr parser_;

    base::TimooPointCloudPtr points_buffer_;

    FrameCloudCallBack frame_cloud_callback_;

    // Thread tools
    std::shared_ptr<std::thread> data_handle_thread_ = nullptr;
    std::shared_ptr<std::thread> data_get_thread_ = nullptr;
    std::atomic<bool> running_is_stop_;

public:
    void registerFrameCloudCallBack(std::function<void(base::TimooPointCloudPtr)> func) {
        frame_cloud_callback_ = std::move(func);
    }

};


} // namespace driver
} // namespace timoo
