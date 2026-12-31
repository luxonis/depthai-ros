#include "depthai_filters/wls_filter.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>

#if __has_include("cv_bridge/cv_bridge.hpp")
    #include "cv_bridge/cv_bridge.hpp"
#else
    #include "cv_bridge/cv_bridge.h"
#endif
#include "depthai_filters/utils.hpp"

namespace depthai_filters {

WLSFilter::WLSFilter(const rclcpp::NodeOptions& options) : rclcpp::Node("wls_filter", options) {
    onInit();
}
void WLSFilter::onInit() {
    disparityImgSub.subscribe(this, "stereo/image_raw", subscriberQoS(10));
    leftImgSub.subscribe(this, "left/image_raw", subscriberQoS(10));
    disparityInfoSub.subscribe(this, "stereo/camera_info", subscriberQoS(10));
    sync = std::make_unique<message_filters::Synchronizer<syncPolicy>>(syncPolicy(10), disparityImgSub, disparityInfoSub, leftImgSub);
    sync->registerCallback(std::bind(&WLSFilter::wlsCB, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    filter = cv::ximgproc::createDisparityWLSFilterGeneric(false);
    filter->setLambda(this->declare_parameter<double>("lambda", 8000.0));
    filter->setSigmaColor(this->declare_parameter<double>("sigma_color", 1.5));
    maxDisparity = this->declare_parameter<double>("max_disparity", 760.0);
    // DepthAI's default subpixel configuration has three fractional bits.
    // Keep max_disparity accepted for existing configurations; it is a search
    // range, not a conversion between disparity pixels and metric depth.
    const auto disparityScale = this->declare_parameter<double>("disparity_scale", 8.0);
    if(!std::isfinite(disparityScale) || disparityScale <= 0) {
        throw std::invalid_argument("disparity_scale must be finite and positive");
    }
    paramCBHandle = this->add_on_set_parameters_callback(std::bind(&WLSFilter::parameterCB, this, std::placeholders::_1));
    depthPub = image_transport::create_camera_publisher(this, "wls_filtered");
}

rcl_interfaces::msg::SetParametersResult WLSFilter::parameterCB(const std::vector<rclcpp::Parameter>& params) {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    for(const auto& p : params) {
        if(p.get_name() == "disparity_scale" && (!std::isfinite(p.as_double()) || p.as_double() <= 0)) {
            res.successful = false;
            res.reason = "disparity_scale must be finite and positive";
            return res;
        }
    }
    for(const auto& p : params) {
        if(p.get_name() == "lambda") {
            filter->setLambda(p.as_double());
        } else if(p.get_name() == "sigma_color") {
            filter->setSigmaColor(p.as_double());
        } else if(p.get_name() == "max_disparity") {
            maxDisparity = p.as_double();
        }
    }
    return res;
}

void WLSFilter::wlsCB(const sensor_msgs::msg::Image::ConstSharedPtr& disp,
                      const sensor_msgs::msg::CameraInfo::ConstSharedPtr& disp_info,
                      const sensor_msgs::msg::Image::ConstSharedPtr& leftImg) {
    cv::Mat leftFrame = utils::msgToMat(this->get_logger(), leftImg, sensor_msgs::image_encodings::MONO8);
    cv::Mat dispFrame;

    dispFrame = utils::msgToMat(this->get_logger(), disp, disp->encoding);
    if(leftFrame.empty() || dispFrame.empty() || leftFrame.size() != dispFrame.size()) return;
    double scale = 1.0;
    if(disp->encoding == sensor_msgs::image_encodings::TYPE_16UC1 || disp->encoding == sensor_msgs::image_encodings::MONO16) {
        scale = this->get_parameter("disparity_scale").as_double();
    } else if(disp->encoding != sensor_msgs::image_encodings::MONO8 && disp->encoding != sensor_msgs::image_encodings::TYPE_32FC1) {
        RCLCPP_ERROR(this->get_logger(), "Unsupported disparity encoding: %s", disp->encoding.c_str());
        return;
    }
    // OpenCV WLS expects signed disparity with four fractional bits.
    cv::Mat fixedDisparity;
    dispFrame.convertTo(fixedDisparity, CV_16SC1, 16.0 / scale);
    cv::Mat dispFiltered;
    sensor_msgs::msg::CameraInfo depthInfo = *disp_info;
    filter->filter(fixedDisparity, leftFrame, dispFiltered);
    sensor_msgs::msg::Image depth;
    // The native disparity scale is unchanged when the image/baseline rotates.
    const auto factor = std::hypot(depthInfo.p[3], depthInfo.p[7]) * 1000.0 * 16.0;
    cv::Mat depthOut(dispFiltered.size(), CV_16UC1);
    depthOut.forEach<uint16_t>([&](uint16_t& pixel, const int* position) {
        const auto disparity = dispFiltered.at<int16_t>(position);
        const auto millimeters = disparity > 0 ? factor / disparity : 0.0;
        pixel = fixedDisparity.at<int16_t>(position) > 0 && std::isfinite(millimeters) && millimeters >= 1.0 && millimeters <= 65535.0
                    ? static_cast<uint16_t>(std::lround(millimeters))
                    : 0;
    });
    cv_bridge::CvImage(disp->header, sensor_msgs::image_encodings::TYPE_16UC1, depthOut).toImageMsg(depth);
    depthPub.publish(depth, depthInfo);
}
}  // namespace depthai_filters

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(depthai_filters::WLSFilter);
