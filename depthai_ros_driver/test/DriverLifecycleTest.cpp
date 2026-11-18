#include <gtest/gtest.h>

#include "depthai_ros_driver/driver.hpp"
#include "rclcpp/rclcpp.hpp"

TEST(DriverLifecycle, UnloadingBeforeStartupDoesNotLeaveADanglingShutdownCallback) {
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    // No executor is spun, so no device is opened. Unloading a component before
    // its startup timer fires must remove all ownership and shutdown references.
    auto driver = std::make_shared<depthai_ros_driver::Driver>(rclcpp::NodeOptions().context(context));
    std::weak_ptr<depthai_ros_driver::Driver> unloaded = driver;
    driver.reset();
    EXPECT_TRUE(unloaded.expired());
    EXPECT_TRUE(context->shutdown("component already unloaded"));
}
