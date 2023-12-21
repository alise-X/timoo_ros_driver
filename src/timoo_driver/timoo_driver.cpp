
#include "timoo_driver.h"

#include "common/common.h"
#include "input/input_factory.h"
#include "data_parser/parser_factory.h"
#include "interface/base_data.h"
#include <cstddef>


namespace timoo {
namespace driver {

#define GPS_PACKAGE_SIZE 512

// Timoo sensor buffer size
static std::map<base::SensorType, size_t> SENSOR_BUFFER_SIZE{
    {base::SensorType::TIMOO16, 1206},
    {base::SensorType::TIMOO1550, 1280},
};


TimooDriver::TimooDriver() {}


TimooDriver::~TimooDriver() {
    // Stop running
    Stop();
}
void TimooDriver::afterReadEnd()
{
    std::cout << "[TimooDriver] Reading End." << std::endl;
}

void TimooDriver::afterReadFail()
{
    std::cout << "[TimooDriver] Reading Fail." << std::endl;
}


bool TimooDriver::Init(base::DeviceConfig config) {

    if (config.file_name.empty()) {
        input_ = InputFactory::MakeInputUDP(config.udp_port, SENSOR_BUFFER_SIZE[config.lidar_type]);
    } else {
        input_ = InputFactory::MakeInputPCAP(config.file_name, 0.1);
    }

    parser_ = ParserFactory::MakeDataParser(config.lidar_type);
    parser_->Init(config);

    running_is_stop_ = false;

    return true;
}

void TimooDriver::dataGettingFunc()
{

    // Get one package
    while (!running_is_stop_)
    {
        
        // Read data
        RawDataPtr data(new RawData);
        int res = input_->GetPackage(data.get());

        // Check result
        if (res == -2) // there are no more packets to read
        {
            afterReadEnd();
            return;
        }
        else if (res == -1) // an error occurred
        {
            afterReadFail();
            return;
        }

        // Parse data
        if (data->size == GPS_PACKAGE_SIZE) {
            // TODO: GPS data or other data type
        } else {
            // Set raw data to parser
            static int count = 0;
            // std::cout << "set raw data" << std::endl;
            parser_->SetRawData(data);
            data = nullptr;
            // std::cout << "set raw data finish " << count++ << std::endl;
        }

        std::this_thread::sleep_for(std::chrono::duration<double>(0.001));
    }
}

void TimooDriver::collectPoints(base::TimooPacketDataPtr& pkt_data)
{
    if (pkt_data == nullptr || pkt_data->points.empty()) { return; }

    if (points_buffer_ == nullptr) {
        points_buffer_ = std::make_shared<base::TimooPointCloud>();
        points_buffer_->timestamp = pkt_data->timestamp;
    }


    if (pkt_data->is_last_packet) {

        points_buffer_->points.insert(points_buffer_->points.end(), 
                                      pkt_data->points.begin(), pkt_data->points.begin() + pkt_data->cut_point_index);

        // TODO: add 头尾时间的判断，如果是尾时间需在此处修改points_buffer时间
        frame_cloud_callback_(points_buffer_);

        // Restart insert next frame points to points_buffer_
        points_buffer_->points.clear();

        points_buffer_->timestamp = pkt_data->timestamp;
        points_buffer_->points.insert(points_buffer_->points.end(), 
                                      pkt_data->points.begin() + pkt_data->cut_point_index, 
                                      pkt_data->points.end());
    } else {

        points_buffer_->points.insert(points_buffer_->points.end(), pkt_data->points.begin(), pkt_data->points.end());
    }
}


void TimooDriver::dataHandlingFunc()
{
    // Get one package
    while (!running_is_stop_)
    {
        base::TimooPacketDataPtr timoo_pkt_data;
        int res = parser_->ParsingRawData(timoo_pkt_data);

        // Rawdata buffer is empty, waiting a little bit moment
        if (res == -1) {
            std::this_thread::sleep_for(std::chrono::duration<double>(0.005));
        }

        // after handle data
        if (timoo_pkt_data) { collectPoints(timoo_pkt_data); }
    }
}

void TimooDriver::Start()
{
    running_is_stop_ = false;

    if (data_handle_thread_ == nullptr)
    {
        data_handle_thread_ = std::make_shared<std::thread>([this]()
        {
            this->dataHandlingFunc();
        });
    }

    if (data_get_thread_ == nullptr)
    {
        data_get_thread_ = std::make_shared<std::thread>([this]()
        {
            this->dataGettingFunc();
        });
    }
}

void TimooDriver::Stop()
{

    std::cout << "driver stop " << std::endl;
    running_is_stop_ = true;

    if (data_handle_thread_ != nullptr)
    {
        data_handle_thread_->join();
        data_handle_thread_ = nullptr;
    }

    if (data_get_thread_ != nullptr)
    {
        data_get_thread_->join();
        data_get_thread_ = nullptr;
    }
}

} // namespace driver
} // namespace timoo
