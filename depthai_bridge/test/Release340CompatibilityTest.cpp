#include <gtest/gtest.h>

#include "Release340Client.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "depthai_bridge/ImageConverter.hpp"
#include "depthai_bridge/TFPublisher.hpp"
#include "rclcpp/rclcpp.hpp"

TEST(Release340Compatibility, BridgeLayoutsMatchReleaseAllocations) {
    const auto release = release340BridgeLayouts();
    ASSERT_EQ(release.size(), 2u);
    EXPECT_EQ(release[0].size, sizeof(depthai_bridge::TFPublisher));
    EXPECT_EQ(release[0].alignment, alignof(depthai_bridge::TFPublisher));
    EXPECT_EQ(release[1].size, sizeof(depthai_bridge::ImageConverter));
    EXPECT_EQ(release[1].alignment, alignof(depthai_bridge::ImageConverter));
}

TEST(Release340Compatibility, OldInlineGetterUsesTheCorrectMemberOffset) {
    ASSERT_EQ(release340BridgeLayouts()[1].size, sizeof(depthai_bridge::ImageConverter));
    EXPECT_EQ(release340ImageConverterClient(), "libx265");
}

TEST(Release340Compatibility, OldConstructorLinksAndRuns) {
    ASSERT_EQ(release340BridgeLayouts()[0].size, sizeof(depthai_bridge::TFPublisher));
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    {
        auto node = std::make_shared<rclcpp::Node>("oak", rclcpp::NodeOptions().context(context));
        dai::CalibrationHandler calibration(ament_index_cpp::get_package_share_directory("depthai_bridge") + "/resources/cal.json");
        const auto xml = release340TFPublisherClient(node, calibration);
        EXPECT_NE(xml.find("OAK-D.stl"), std::string::npos);
        EXPECT_NE(xml.find("oak_model_origin"), std::string::npos);
    }
    context->shutdown("test complete");
}
