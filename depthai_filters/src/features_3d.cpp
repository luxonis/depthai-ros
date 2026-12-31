#include "depthai_filters/features_3d.hpp"

#include <cmath>
#include <limits>

#if __has_include("cv_bridge/cv_bridge.hpp")
    #include "cv_bridge/cv_bridge.hpp"
#else
    #include "cv_bridge/cv_bridge.h"
#endif
#include "depthai_filters/utils.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "opencv2/opencv.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace depthai_filters {

Features3D::Features3D(const rclcpp::NodeOptions& options) : rclcpp::Node("features3d", options) {
    onInit();
}
void Features3D::onInit() {
    depthSub.subscribe(this, "stereo/image_raw", subscriberQoS(10));
    infoSub.subscribe(this, "stereo/camera_info", subscriberQoS(10));
    featureSub.subscribe(this, "feature_tracker/tracked_features", subscriberQoS(10));
    sync = std::make_unique<message_filters::Synchronizer<syncPolicy>>(syncPolicy(10), depthSub, infoSub, featureSub);
    sync->registerCallback(std::bind(&Features3D::overlayCB, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    pclPub = this->create_publisher<sensor_msgs::msg::PointCloud2>("features", 10);
    overlayPub = this->create_publisher<sensor_msgs::msg::Image>("overlay", 10);
    desqueeze = this->declare_parameter<bool>("desqueeze", false);
}
float Features3D::getDepthAt(int x, int y, const sensor_msgs::msg::Image::ConstSharedPtr& depth_image) {
    // Assuming depth image is of encoding type 16UC1 (16-bit depth, unsigned)
    if(x < 0 || y < 0 || x >= int(depth_image->width) || y >= int(depth_image->height)) return std::numeric_limits<float>::quiet_NaN();
    int row_step = depth_image->step;        // bytes per row
    int pixel_index = y * row_step + x * 2;  // 2 bytes per pixel for 16-bit image

    // Get the 16-bit depth value
    uint16_t depth_raw = *(uint16_t*)(&depth_image->data[pixel_index]);

    // Convert to meters or appropriate unit (this depends on your depth sensor configuration)
    // Often, raw values are in millimeters, so convert to meters.
    float depth_meters = depth_raw * 0.001;

    return depth_meters;
}
void Features3D::overlayCB(const sensor_msgs::msg::Image::ConstSharedPtr& depth,
                           const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info,
                           const depthai_ros_msgs::msg::TrackedFeatures::ConstSharedPtr& features) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = info->header.frame_id;  // Set this to your camera's frame
    cloud.header.stamp = depth->header.stamp;
    cloud.height = 1;
    cloud.width = features->features.size();  // assuming features is your vector of 2D points
    sensor_msgs::PointCloud2Modifier pcd_modifier(cloud);
    pcd_modifier.setPointCloud2FieldsByString(1, "xyz");
    sensor_msgs::PointCloud2Iterator<float> out_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> out_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> out_z(cloud, "z");
    double fx = info->k[0];
    double fy = info->k[4];
    double cx = info->k[2];
    double cy = info->k[5];
    for(const auto& feature : features->features) {
        // Check the floating-point coordinates before truncation: -0.25 must
        // not become pixel zero, and NaN/infinity must never be cast to int.
        const auto x = feature.position.x, y = feature.position.y;
        const bool inside = std::isfinite(x) && std::isfinite(y) && x >= 0 && y >= 0 && x < depth->width && y < depth->height;
        float depthVal = inside ? getDepthAt(static_cast<int>(x), static_cast<int>(y), depth) : std::numeric_limits<float>::quiet_NaN();
        *out_x = (feature.position.x - cx) * depthVal / fx;
        *out_y = (feature.position.y - cy) * depthVal / fy;
        *out_z = depthVal;
        ++out_x;
        ++out_y;
        ++out_z;
    }
    pclPub->publish(cloud);
}

}  // namespace depthai_filters
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(depthai_filters::Features3D);
