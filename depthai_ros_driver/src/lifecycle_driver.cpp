#include "depthai_ros_driver/lifecycle_driver.hpp"

#include "rclcpp_components/register_node_macro.hpp"

namespace depthai_ros_driver {

LifecycleDriver::LifecycleDriver(const rclcpp::NodeOptions& options) : rclcpp_lifecycle::LifecycleNode("driver_lifecycle", options), driverOptions_(options) {}

LifecycleDriver::~LifecycleDriver() {
    if(driver_) {
        driver_->stop();
        driver_.reset();
    }
}

LifecycleDriver::CallbackReturn LifecycleDriver::on_configure(const rclcpp_lifecycle::State&) {
    if(!driver_) {
        driver_ = std::make_shared<Driver>(driverOptions_, false);
    }
    return CallbackReturn::SUCCESS;
}

LifecycleDriver::CallbackReturn LifecycleDriver::on_activate(const rclcpp_lifecycle::State&) {
    if(!driver_) {
        RCLCPP_ERROR(get_logger(), "Cannot activate LifecycleDriver before configure.");
        return CallbackReturn::FAILURE;
    }
    if(!driver_->start()) {
        RCLCPP_ERROR(get_logger(), "LifecycleDriver failed to start underlying DepthAI driver.");
        return CallbackReturn::FAILURE;
    }
    return CallbackReturn::SUCCESS;
}

LifecycleDriver::CallbackReturn LifecycleDriver::on_deactivate(const rclcpp_lifecycle::State&) {
    if(driver_) {
        driver_->stop();
    }
    return CallbackReturn::SUCCESS;
}

LifecycleDriver::CallbackReturn LifecycleDriver::on_cleanup(const rclcpp_lifecycle::State&) {
    if(driver_) {
        driver_->stop();
        driver_.reset();
    }
    return CallbackReturn::SUCCESS;
}

LifecycleDriver::CallbackReturn LifecycleDriver::on_shutdown(const rclcpp_lifecycle::State&) {
    if(driver_) {
        driver_->stop();
        driver_.reset();
    }
    return CallbackReturn::SUCCESS;
}

}  // namespace depthai_ros_driver

RCLCPP_COMPONENTS_REGISTER_NODE(depthai_ros_driver::LifecycleDriver)
