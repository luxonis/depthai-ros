#pragma once

#include <cstddef>

// Humble ships only the .h message_filters headers; Jazzy and newer also ship .hpp.
#if __has_include("message_filters/subscriber.hpp")
    #include "message_filters/subscriber.hpp"
    #include "message_filters/synchronizer.hpp"
#else
    #include "message_filters/subscriber.h"
    #include "message_filters/synchronizer.h"
#endif
#include "rclcpp/qos.hpp"
#include "rclcpp/version.h"

namespace depthai_filters {
// message_filters::Subscriber::subscribe takes rclcpp::QoS from Kilted (rclcpp 29), rmw_qos_profile_t before.
inline auto subscriberQoS(size_t depth) {
#if RCLCPP_VERSION_MAJOR >= 29
    return rclcpp::QoS(depth);
#else
    return rclcpp::QoS(depth).get_rmw_qos_profile();
#endif
}
}  // namespace depthai_filters
