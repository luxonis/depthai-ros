// This translation unit sees only the frozen 3.4.0 definitions of these classes.
#include "Release340Client.hpp"

#include <algorithm>
#include <array>
#include <new>
#include <stdexcept>

#include "depthai_bridge/ImageConverter.hpp"
#include "depthai_bridge/TFPublisher.hpp"

std::vector<Release340BridgeLayout> release340BridgeLayouts() {
    return {{"TFPublisher", sizeof(depthai_bridge::TFPublisher), alignof(depthai_bridge::TFPublisher)},
            {"ImageConverter", sizeof(depthai_bridge::ImageConverter), alignof(depthai_bridge::ImageConverter)}};
}

std::string release340ImageConverterClient() {
    using depthai_bridge::ImageConverter;
    alignas(ImageConverter) std::array<unsigned char, sizeof(ImageConverter) + 64> storage;
    storage.fill(0xa5);
    auto* converter = new(storage.data()) ImageConverter("camera", false);
    converter->setFFMPEGEncoding("libx265");
    // The release header inlines this getter: it checks the old member offset,
    // not just whether the new library exports a callable setter.
    auto encoding = converter->getFFMPEGEncoding();
    converter->~ImageConverter();
    if(!std::all_of(storage.begin() + sizeof(ImageConverter), storage.end(), [](auto byte) { return byte == 0xa5; })) {
        throw std::runtime_error("ImageConverter wrote past the allocation made by a 3.4.0 client");
    }
    return encoding;
}

std::string release340TFPublisherClient(std::shared_ptr<rclcpp::Node> node, const dai::CalibrationHandler& calibration) {
    // Allocates and destroys using the release layout, calls the release's
    // constructor symbol (without the subsequently added tfPrefix argument).
    auto publisher = std::make_unique<depthai_bridge::TFPublisher>(node, calibration, std::vector<dai::CameraFeatures>{}, "oak", "OAK-D");
    return publisher->getURDF();
}
