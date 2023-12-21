
#pragma once
#include <memory>
#include <string>
#include <vector>


namespace timoo {
namespace driver {


struct RawData
{
    // const u_char* data;
    std::vector<u_char> d;
    int size;
    double time;

};

typedef std::shared_ptr<RawData> RawDataPtr;

} // namespace driver
} // namespace timoo
