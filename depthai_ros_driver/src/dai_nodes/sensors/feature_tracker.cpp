#include "depthai_ros_driver_v3/dai_nodes/sensors/feature_tracker.hpp"

#include <algorithm>
#include <stdexcept>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/FeatureTracker.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai_bridge/OutputRotation.hpp"
#include "depthai_bridge/TrackedFeaturesConverter.hpp"
#include "depthai_ros_driver_v3/param_handlers/feature_tracker_param_handler.hpp"
#include "depthai_ros_driver_v3/utils.hpp"
#include "depthai_ros_msgs_v3/msg/tracked_features.hpp"
#include "rclcpp/node.hpp"

namespace depthai_ros_driver {
namespace dai_nodes {
FeatureTracker::FeatureTracker(const std::string& daiNodeName,
                               std::shared_ptr<rclcpp::Node> node,
                               std::shared_ptr<dai::Pipeline> pipeline,
                               const std::string& deviceName,
                               bool rsCompat,
                               int width,
                               int height)
    : BaseNode(daiNodeName, node, pipeline, deviceName, rsCompat) {
    RCLCPP_DEBUG(getLogger(), "Creating node %s", daiNodeName.c_str());
    getParentName(daiNodeName);
    setNames();
    featureNode = pipeline->create<dai::node::FeatureTracker>();
    ph = std::make_unique<param_handlers::FeatureTrackerParamHandler>(node, daiNodeName, deviceName, rsCompat);
    ph->declareParams(featureNode);
    if(pipeline->getDefaultDevice()->getPlatform() == dai::Platform::RVC4) cropForRvc4(*pipeline, width, height);
    RCLCPP_DEBUG(getLogger(), "Node %s created", daiNodeName.c_str());
}
FeatureTracker::~FeatureTracker() = default;

void FeatureTracker::getParentName(const std::string& fullName) {
    auto endIdx = fullName.find("_");
    parentName = fullName.substr(0, endIdx);
}

void FeatureTracker::setNames() {
    featureQName = parentName + getName() + "_queue";
}

void FeatureTracker::setInOut(std::shared_ptr<dai::Pipeline> /* pipeline */) {}

void FeatureTracker::cropForRvc4(dai::Pipeline& pipeline, int width, int height) {
    if(getROSNode()->get_parameter("driver.i_output_rotation_deg").as_int() % 180) std::swap(width, height);
    const int cropWidth = std::min(width, 1920) / 128 * 128, cropHeight = std::min(height, 1080) / 32 * 32;
    if(cropWidth == width && cropHeight == height) return;
    if(!cropWidth || !cropHeight) throw std::invalid_argument("The RVC4 feature tracker needs an image of at least 128x32");
    RCLCPP_WARN(
        getLogger(),
        "%s: RVC4 needs a width divisible by 128, up to 1920, and a height divisible by 32, up to 1080. Tracking the top-left %dx%d of the %dx%d image.",
        getName().c_str(),
        cropWidth,
        cropHeight,
        width,
        height);
    // A top-left crop keeps feature coordinates valid in the published image.
    cropNode = pipeline.create<dai::node::ImageManip>();
    cropNode->setRunOnHost(false);
    cropNode->setMaxOutputFrameSize(cropWidth * cropHeight);
    cropNode->initialConfig->addCrop(0, 0, cropWidth, cropHeight);
    cropNode->initialConfig->setFrameType(dai::ImgFrame::Type::GRAY8);
    cropNode->out.link(featureNode->inputImage);
}

void FeatureTracker::setupQueues(std::shared_ptr<dai::Device> /* device */) {
    featureQ = featureNode->outputFeatures.createOutputQueue(ph->getParam<int>("i_max_q_size"), false);
    const int rotation = getROSNode()->get_parameter("driver.i_output_rotation_deg").as_int();
    auto tfPrefix = rotation ? depthai_bridge::OutputRotation(rotation).frame(getOpticalFrameName(parentName)) : getOpticalFrameName(parentName);
    rclcpp::PublisherOptions options;
    options.qos_overriding_options = rclcpp::QosOverridingOptions();
    featureConverter = std::make_unique<depthai_bridge::TrackedFeaturesConverter>(tfPrefix, ph->getParam<bool>("i_get_base_device_timestamp"));
    featureConverter->setUpdateRosBaseTimeOnToRosMsg(ph->getParam<bool>("i_update_ros_base_time_on_ros_msg"));

    featurePub = getROSNode()->create_publisher<depthai_ros_msgs_v3::msg::TrackedFeatures>("~/" + getName() + "/tracked_features", 10, options);
    callbackId = featureQ->addCallback(std::bind(&FeatureTracker::featureQCB, this, std::placeholders::_1, std::placeholders::_2));
}

void FeatureTracker::closeQueues() {
    if(featureQ) {
        if(callbackId >= 0) {
            // removeCallback also waits for any in-flight callback to finish.
            featureQ->removeCallback(callbackId);
            callbackId = -1;
        }
        featureQ->close();
    }
}

void FeatureTracker::featureQCB(const std::string& /*name*/, const std::shared_ptr<dai::ADatatype>& data) {
    if(!rclcpp::ok()) return;
    auto featureData = std::dynamic_pointer_cast<dai::TrackedFeatures>(data);
    std::deque<depthai_ros_msgs_v3::msg::TrackedFeatures> deq;
    featureConverter->toRosMsg(featureData, deq);
    while(deq.size() > 0) {
        auto currMsg = deq.front();
        featurePub->publish(currMsg);
        deq.pop_front();
    }
}

void FeatureTracker::link(dai::Node::Input& in, int /*linkType*/) {
    featureNode->outputFeatures.link(in);
}

dai::Node::Input& FeatureTracker::getInput(int /*linkType*/) {
    return cropNode ? cropNode->inputImage : featureNode->inputImage;
}

}  // namespace dai_nodes
}  // namespace depthai_ros_driver
