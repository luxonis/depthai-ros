// Built with the frozen release include tree first, separately from the tests.
#include "Release340Client.hpp"

#include <algorithm>
#include <array>
#include <new>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai/pipeline/node/Script.hpp"
#include "depthai_ros_driver/dai_nodes/nn/detection.hpp"
#include "depthai_ros_driver/dai_nodes/nn/segmentation.hpp"
#include "depthai_ros_driver/dai_nodes/nn/spatial_detection.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/camera.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/img_pub.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/rgbd.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_wrapper.hpp"
#include "depthai_ros_driver/driver.hpp"

using namespace depthai_ros_driver;

std::vector<Release340DriverLayout> release340DriverLayouts() {
    return {{"BaseNode", sizeof(dai_nodes::BaseNode), alignof(dai_nodes::BaseNode)},
            {"Driver", sizeof(Driver), alignof(Driver)},
            {"ImagePublisher", sizeof(dai_nodes::sensor_helpers::ImagePublisher), alignof(dai_nodes::sensor_helpers::ImagePublisher)},
            {"Camera", sizeof(dai_nodes::Camera), alignof(dai_nodes::Camera)},
            {"SensorWrapper", sizeof(dai_nodes::SensorWrapper), alignof(dai_nodes::SensorWrapper)},
            {"RGBD", sizeof(dai_nodes::RGBD), alignof(dai_nodes::RGBD)},
            {"Detection", sizeof(dai_nodes::nn::Detection), alignof(dai_nodes::nn::Detection)},
            {"SpatialDetection", sizeof(dai_nodes::nn::SpatialDetection), alignof(dai_nodes::nn::SpatialDetection)},
            {"Segmentation", sizeof(dai_nodes::nn::Segmentation), alignof(dai_nodes::nn::Segmentation)}};
}

namespace {
template <class T, class... Args>
bool releaseAllocation(Args&&... args) {
    alignas(T) std::array<unsigned char, sizeof(T) + 64> storage;
    storage.fill(0xa5);
    auto* object = new(storage.data()) T(std::forward<Args>(args)...);
    object->~T();
    return std::all_of(storage.begin() + sizeof(T), storage.end(), [](auto byte) { return byte == 0xa5; });
}

class ReleaseProbe : public dai_nodes::BaseNode {
   public:
    using BaseNode::BaseNode;
    void setupQueues(std::shared_ptr<dai::Device>) override {}
    void setNames() override {}
    void setInOut(std::shared_ptr<dai::Pipeline>) override {}
    void closeQueues() override {}
};
}  // namespace

bool release340DriverClient(std::shared_ptr<rclcpp::Node> node, std::shared_ptr<dai::Device> device) {
    {
        auto pipeline = std::make_shared<dai::Pipeline>(device);
        auto source = pipeline->create<dai::node::ImageManip>();
        auto consumer = pipeline->create<dai::node::Script>();
        // Emits calls to both the release ImagePublisher constructor and the
        // original BaseNode::setupOutput symbol, rather than defaulted new ones.
        if(!releaseAllocation<dai_nodes::sensor_helpers::ImagePublisher>(node, pipeline, "legacy", &source->out)) return false;
        ReleaseProbe probe("legacy", node, pipeline, device->getDeviceName(), false);
        auto publisher = probe.setupOutput(pipeline, "legacy", &source->out);
        publisher->link(consumer->inputs["in"]);
        if(probe.getFrameName("frame") != std::string(node->get_name()) + "_frame") return false;
    }
    {
        auto pipeline = std::make_shared<dai::Pipeline>(device);
        if(!releaseAllocation<dai_nodes::Camera>("legacy_camera", node, pipeline, device->getDeviceName(), false, dai::CameraBoardSocket::CAM_A, true)) {
            return false;
        }
    }
    {
        auto pipeline = std::make_shared<dai::Pipeline>(device);
        if(!releaseAllocation<dai_nodes::SensorWrapper>("legacy_wrapper", node, pipeline, device->getDeviceName(), false, dai::CameraBoardSocket::CAM_A)) {
            return false;
        }
    }
    return true;
}
