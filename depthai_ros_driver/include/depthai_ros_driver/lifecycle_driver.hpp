#pragma once

#include <memory>

#include "depthai_ros_driver/driver.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace depthai_ros_driver {

class LifecycleDriver : public rclcpp_lifecycle::LifecycleNode {
   public:
    using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

    explicit LifecycleDriver(const rclcpp::NodeOptions& options);
    ~LifecycleDriver() override;

    CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;

    std::shared_ptr<Driver> getDriver() const {
        return driver_;
    }

   private:
    rclcpp::NodeOptions driverOptions_;
    std::shared_ptr<Driver> driver_;
};

}  // namespace depthai_ros_driver
