#pragma once

#include <cstddef>
#include <memory>
#include <vector>

namespace dai {
class Device;
}
namespace rclcpp {
class Node;
}

struct Release340DriverLayout {
    const char* name;
    std::size_t size;
    std::size_t alignment;
};

std::vector<Release340DriverLayout> release340DriverLayouts();
bool release340DriverClient(std::shared_ptr<rclcpp::Node> node, std::shared_ptr<dai::Device> device);
