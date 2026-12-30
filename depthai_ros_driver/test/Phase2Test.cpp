#include <gtest/gtest.h>

#include <stdexcept>

#include "depthai_ros_driver/lifecycle_driver.hpp"
#include "depthai_ros_driver/utils.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

TEST(Phase2Utils, ParsesImageTypesCaseInsensitively) {
    using depthai_ros_driver::utils::parseImageType;
    EXPECT_EQ(parseImageType("NV12"), dai::ImgFrame::Type::NV12);
    EXPECT_EQ(parseImageType("nv12"), dai::ImgFrame::Type::NV12);
    EXPECT_EQ(parseImageType("BGR888i"), dai::ImgFrame::Type::BGR888i);
    EXPECT_EQ(parseImageType("bgr8"), dai::ImgFrame::Type::BGR888i);
    EXPECT_EQ(parseImageType("RGB888i"), dai::ImgFrame::Type::RGB888i);
    EXPECT_EQ(parseImageType("rgb8"), dai::ImgFrame::Type::RGB888i);
    EXPECT_EQ(parseImageType("GRAY8"), dai::ImgFrame::Type::GRAY8);
    EXPECT_EQ(parseImageType("mono8"), dai::ImgFrame::Type::GRAY8);
    EXPECT_THROW(parseImageType("YUV422"), std::invalid_argument);
}

TEST(Phase2Utils, BuildsQosProfiles) {
    using depthai_ros_driver::utils::makeQos;
    const auto reliable = makeQos(5, "RELIABLE");
    EXPECT_EQ(reliable.reliability(), rclcpp::ReliabilityPolicy::Reliable);
    EXPECT_EQ(reliable.depth(), 5u);

    const auto bestEffort = makeQos(3, "best_effort");
    EXPECT_EQ(bestEffort.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
    EXPECT_EQ(bestEffort.depth(), 3u);

    const auto sensorData = makeQos(2, "sensor_data");
    EXPECT_EQ(sensorData.reliability(), rclcpp::ReliabilityPolicy::BestEffort);
    EXPECT_EQ(sensorData.depth(), 2u);

    EXPECT_THROW(makeQos(1, "UNKNOWN"), std::invalid_argument);
}

TEST(LifecycleDriver, ConfigureCleanupAndShutdownTransitionsWithoutDevice) {
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    {
        auto options = rclcpp::NodeOptions().context(context);
        auto lifecycle = std::make_shared<depthai_ros_driver::LifecycleDriver>(options);
        EXPECT_EQ(lifecycle->get_current_state().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
        EXPECT_EQ(lifecycle->getDriver(), nullptr);

        const auto configured = lifecycle->configure();
        EXPECT_EQ(configured.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
        ASSERT_NE(lifecycle->getDriver(), nullptr);
        EXPECT_FALSE(lifecycle->getDriver()->isRunning());

        const auto cleaned = lifecycle->cleanup();
        EXPECT_EQ(cleaned.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
        EXPECT_EQ(lifecycle->getDriver(), nullptr);

        const auto finalized = lifecycle->shutdown();
        EXPECT_EQ(finalized.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
    }
    EXPECT_TRUE(context->shutdown("phase2 lifecycle test complete"));
}
