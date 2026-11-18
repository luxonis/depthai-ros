#include "depthai_ros_driver/dai_nodes/sensors/feature_tracker.hpp"

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/FeatureTracker.hpp"
#include "depthai_bridge/OutputRotation.hpp"
#include "depthai_bridge/TrackedFeaturesConverter.hpp"
#include "depthai_ros_driver/detail/abi_state.hpp"
#include "depthai_ros_driver/param_handlers/feature_tracker_param_handler.hpp"
#include "depthai_ros_driver/utils.hpp"
#include "depthai_ros_msgs/msg/tracked_features.hpp"
#include "rclcpp/node.hpp"

namespace depthai_ros_driver {
namespace dai_nodes {
namespace {
struct FeatureTrackerState {
    int callbackId = -1;
};
}  // namespace
FeatureTracker::FeatureTracker(
    const std::string& daiNodeName, std::shared_ptr<rclcpp::Node> node, std::shared_ptr<dai::Pipeline> pipeline, const std::string& deviceName, bool rsCompat)
    : BaseNode(daiNodeName, node, pipeline, deviceName, rsCompat) {
    RCLCPP_DEBUG(getLogger(), "Creating node %s", daiNodeName.c_str());
    getParentName(daiNodeName);
    setNames();
    featureNode = pipeline->create<dai::node::FeatureTracker>();
    ph = std::make_unique<param_handlers::FeatureTrackerParamHandler>(node, daiNodeName, deviceName, rsCompat);
    ph->declareParams(featureNode);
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

void FeatureTracker::setupQueues(std::shared_ptr<dai::Device> /* device */) {
    featureQ = featureNode->outputFeatures.createOutputQueue(ph->getParam<int>("i_max_q_size"), false);
    const int rotation = getROSNode()->get_parameter("driver.i_output_rotation_deg").as_int();
    auto tfPrefix = rotation ? depthai_bridge::OutputRotation(rotation).frame(getOpticalFrameName(parentName)) : getOpticalFrameName(parentName);
    rclcpp::PublisherOptions options;
    options.qos_overriding_options = rclcpp::QosOverridingOptions();
    featureConverter = std::make_unique<depthai_bridge::TrackedFeaturesConverter>(tfPrefix, ph->getParam<bool>("i_get_base_device_timestamp"));
    featureConverter->setUpdateRosBaseTimeOnToRosMsg(ph->getParam<bool>("i_update_ros_base_time_on_ros_msg"));

    featurePub = getROSNode()->create_publisher<depthai_ros_msgs::msg::TrackedFeatures>("~/" + getName() + "/tracked_features", 10, options);
    detail::abiState<FeatureTrackerState>(this)->callbackId =
        featureQ->addCallback(std::bind(&FeatureTracker::featureQCB, this, std::placeholders::_1, std::placeholders::_2));
}

void FeatureTracker::closeQueues() {
    if(featureQ) {
        auto state = detail::abiState<FeatureTrackerState>(this);
        if(state->callbackId >= 0) {
            // removeCallback also waits for any in-flight callback to finish.
            featureQ->removeCallback(state->callbackId);
            state->callbackId = -1;
        }
        featureQ->close();
    }
}

void FeatureTracker::featureQCB(const std::string& /*name*/, const std::shared_ptr<dai::ADatatype>& data) {
    if(!rclcpp::ok()) return;
    auto featureData = std::dynamic_pointer_cast<dai::TrackedFeatures>(data);
    std::deque<depthai_ros_msgs::msg::TrackedFeatures> deq;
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
    return featureNode->inputImage;
}

}  // namespace dai_nodes
}  // namespace depthai_ros_driver
