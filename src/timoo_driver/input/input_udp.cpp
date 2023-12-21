#include "input_udp.h"

#include <iostream>
#include <string.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <chrono>


namespace timoo {
namespace driver {

static inline double get_current_time_in_seconds() {
    auto now = std::chrono::system_clock::now();
    auto duration = now.time_since_epoch();
    return std::chrono::duration<double>(duration).count();
}


InputUDP::InputUDP() {}

InputUDP::~InputUDP()
{
    if (socket_ >= 0) close(socket_);
}

bool InputUDP::Init(const int port, const size_t buffer_size)
{   
    std::cout << "port:" << port << std::endl;
    std::cout << "buffer size:" << buffer_size << std::endl;
    buffer_size_ = buffer_size;
    data_.resize(buffer_size_);
    // data_ = new u_char[buffer_size];

    // Close last socket
    if (socket_ >= 0) close(socket_);

    // Init new socket
    socket_ = socket(AF_INET, SOCK_DGRAM, 0);
    std::cout << "socket_" << socket_ << std::endl;
    if (socket_ < 0)
    {
        std::cout << "[InputUDP::Init] Socket init error." << std::endl;
        return false;
    }

    // Init new address
    memset(&addr_, 0, sizeof(struct sockaddr_in));
    addr_.sin_family = AF_INET;
    addr_.sin_port = htons(port);
    addr_.sin_addr.s_addr = htonl(INADDR_ANY);

    // Bind socket and address
    if (bind(socket_, (struct sockaddr*)&addr_, sizeof(addr_)) < 0)
    {
        std::cout << "[InputUDP::Init] Socket bind error." << std::endl;
        return false; 
    } 

    return true;
}

int InputUDP::GetPackage(RawData* data) 
{
    if (socket_ < 0) return -1;

    int len = sizeof(addr_);
    size_t nbytes = recvfrom(socket_, data_.data(), buffer_size_, 0, (struct sockaddr*)&addr_, (socklen_t*)&len);
    if (nbytes < 0) 
    {
        std::cout << "[InputUDP::GetPackage] UDP reading error!" << std::endl;
        return -1;
    }
    else
    {
        // data->data = data_;
        data->d.resize(data_.size());
        std::copy(data_.begin(), data_.end(), data->d.begin());

        data->size = nbytes;
        data->time = get_current_time_in_seconds();
    }

    return 0;
}

} // namespace driver
} // namespace timoo
