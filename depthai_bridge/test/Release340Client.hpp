#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace rclcpp {
class Node;
}
namespace dai {
class CalibrationHandler;
}

struct Release340BridgeLayout {
    const char* name;
    std::size_t size;
    std::size_t alignment;
};

std::vector<Release340BridgeLayout> release340BridgeLayouts();
std::string release340ImageConverterClient();
std::string release340TFPublisherClient(std::shared_ptr<rclcpp::Node> node, const dai::CalibrationHandler& calibration);
