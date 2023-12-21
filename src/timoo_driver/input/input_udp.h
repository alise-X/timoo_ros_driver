#pragma once

#include "../interface/base_input.h"

#include <cstddef>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <vector>


namespace timoo {
namespace driver {


class InputUDP : public BaseInput
{
public:
    explicit InputUDP();
    ~InputUDP() override;

    bool Init(const int port, const size_t buffer_size);

    int GetPackage(RawData* data) override;

private:
    int sockfd_;
    in_addr devip_;

    size_t buffer_size_;

    
    int socket_ = -1;
    struct sockaddr_in addr_;

    // Data pointer
    std::vector<u_char> data_;
    // u_char* data_ = nullptr;
};

} // namespace driver
} // namespace timoo
