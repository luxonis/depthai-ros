#include <gtest/gtest.h>

#include <cstdlib>
#include <thread>

#include "depthai_ros_driver/driver.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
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

TEST(DriverLifecycle, StartedDriverIsReleasedAfterContextShutdown) {
    const auto* device = std::getenv("DEPTHAI_ROTATION_TEST_DEVICE");
    if(!device) GTEST_SKIP() << "Select a device to check started-node ownership";
    rclcpp::init(0, nullptr);
    auto context = rclcpp::contexts::get_global_default_context();
    std::vector<rclcpp::Parameter> parameters = {{std::string(device).find('.') == std::string::npos ? "driver.i_device_id" : "driver.i_ip", device},
                                                 {"driver.i_enable_ir", false},
                                                 {"driver.i_publish_tf_from_calibration", false},
                                                 {"pipeline_gen.i_pipeline_type", "RGB"},
                                                 {"pipeline_gen.i_enable_imu", false}};
    auto driver = std::make_shared<depthai_ros_driver::Driver>(rclcpp::NodeOptions().context(context).parameter_overrides(parameters));
    std::weak_ptr<depthai_ros_driver::Driver> released = driver;
    rclcpp::ExecutorOptions options;
    options.context = context;
    rclcpp::executors::SingleThreadedExecutor executor(options);
    executor.add_node(driver);
    auto client = driver->create_client<depthai_ros_driver::Trigger>("~/stop_driver");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while(!client->service_is_ready() && std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    EXPECT_TRUE(client->service_is_ready());
    context->shutdown("started-node ownership test");
    client.reset();
    executor.remove_node(driver);
    driver.reset();
    EXPECT_TRUE(released.expired()) << "Driver retains itself and its DDS entities after shutdown";
}
