
#include "parser_factory.h"

#include "./tm16/tm16_parser.h"

namespace timoo {
namespace driver {

BaseParserPtr ParserFactory::MakeDataParser(const base::SensorType& sensor_type) {

    if (sensor_type == base::SensorType::TIMOO16) {
        auto parser = std::make_shared<TM16DataParser>();
        // if (!parser->Init()) {
        //     return nullptr;
        // }
        return parser;
    }

    return nullptr;

}

BaseParserPtr ParserFactory::MakeDataParser(const std::string& sensor_type) {

    return nullptr;
}


} // namespace driver
} // namespace timoo



