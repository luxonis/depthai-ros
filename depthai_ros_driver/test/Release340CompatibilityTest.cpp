#include <gtest/gtest.h>

#include <cstdlib>

#include "Release340Client.hpp"
#include "depthai/device/Device.hpp"
#include "depthai_ros_driver/dai_nodes/nn/detection.hpp"
#include "depthai_ros_driver/dai_nodes/nn/segmentation.hpp"
#include "depthai_ros_driver/dai_nodes/nn/spatial_detection.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/camera.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/img_pub.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/rgbd.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_wrapper.hpp"
#include "depthai_ros_driver/driver.hpp"

using namespace depthai_ros_driver;

namespace {
std::vector<Release340DriverLayout> currentLayouts() {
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

void assertLayouts() {
    const auto release = release340DriverLayouts();
    const auto current = currentLayouts();
    ASSERT_EQ(release.size(), current.size());
    for(std::size_t i = 0; i < release.size(); ++i) {
        EXPECT_STREQ(release[i].name, current[i].name);
        EXPECT_EQ(release[i].size, current[i].size) << release[i].name;
        EXPECT_EQ(release[i].alignment, current[i].alignment) << release[i].name;
    }
}
}  // namespace

TEST(Release340Compatibility, DriverLayoutsMatchReleaseAllocations) {
    assertLayouts();
}

TEST(Release340Compatibility, ReleaseClientConstructsLinksAndDestroysObjects) {
    assertLayouts();
    if(::testing::Test::HasFailure()) return;
    const auto* deviceId = std::getenv("DEPTHAI_ROTATION_TEST_DEVICE");
    if(!deviceId) GTEST_SKIP() << "Set DEPTHAI_ROTATION_TEST_DEVICE to exercise release constructors";
    auto device = std::make_shared<dai::Device>(dai::DeviceInfo(deviceId));
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    {
        auto node = std::make_shared<rclcpp::Node>("release340_client", rclcpp::NodeOptions().context(context));
        // Deliberately no newly introduced driver parameters: old clients do
        // not declare them. Constructors must retain the release defaults.
        EXPECT_TRUE(release340DriverClient(node, device));
    }
    context->shutdown("test complete");
}
