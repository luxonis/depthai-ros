#include "depthai_ros_driver/dai_nodes/sensors/apriltag.hpp"

#include <algorithm>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/AprilTag.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_wrapper.hpp"
#include "depthai_ros_driver/utils.hpp"
#include "rclcpp/node.hpp"

namespace depthai_ros_driver {
namespace dai_nodes {

AprilTag::AprilTag(const std::string& daiNodeName,
                   std::shared_ptr<rclcpp::Node> node,
                   std::shared_ptr<dai::Pipeline> pipeline,
                   const std::string& deviceName,
                   bool rsCompat,
                   SensorWrapper& sensor)
    : BaseNode(daiNodeName, node, pipeline, deviceName, rsCompat) {
    setNames();
    aprilTagNode = pipeline->create<dai::node::AprilTag>();

    const auto prefix = daiNodeName + ".";
    auto declare = [&](const std::string& key, auto defaultVal) {
        const auto full = prefix + key;
        if(!node->has_parameter(full)) {
            return node->declare_parameter(full, defaultVal);
        }
        return node->get_parameter(full).get_value<decltype(defaultVal)>();
    };

    const auto familyStr = declare("i_family", std::string("TAG_36H11"));
    aprilTagNode->initialConfig->family = utils::parseAprilTagFamily(familyStr);
    aprilTagNode->initialConfig->quadDecimate = declare("i_quad_decimate", 4);
    aprilTagNode->initialConfig->quadSigma = static_cast<float>(declare("i_quad_sigma", 0.0));
    aprilTagNode->initialConfig->refineEdges = declare("i_refine_edges", true);
    aprilTagNode->initialConfig->maxHammingDistance = declare("i_max_hamming_distance", 1);
    maxQSize = declare("i_max_q_size", 8);
    qosReliability = declare("i_qos_reliability", std::string("RELIABLE"));
    const int width = declare("i_width", 640);
    const int height = declare("i_height", 400);
    const float fps = static_cast<float>(declare("i_fps", 30.0));

    frameId = getOpticalFrameName(getSocketName(sensor.getSocketID()));
    sensor.getUnderlyingNode()
        ->requestOutput(std::make_pair(width, height), dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, fps)
        ->link(aprilTagNode->inputImage);
}

AprilTag::~AprilTag() {
    closeQueues();
}

void AprilTag::setNames() {}
void AprilTag::setInOut(std::shared_ptr<dai::Pipeline> /*pipeline*/) {}

void AprilTag::setupQueues(std::shared_ptr<dai::Device> /*device*/) {
    tagQ = aprilTagNode->out.createOutputQueue(maxQSize, false);
    rclcpp::PublisherOptions options;
    options.qos_overriding_options = rclcpp::QosOverridingOptions();
    detPub = getROSNode()->create_publisher<vision_msgs::msg::Detection2DArray>(
        "~/" + getName() + "/detections", utils::makeQos(static_cast<size_t>(maxQSize), qosReliability), options);
    tagQ->addCallback(std::bind(&AprilTag::tagCB, this, std::placeholders::_1, std::placeholders::_2));
}

void AprilTag::closeQueues() {
    if(tagQ && !tagQ->isClosed()) {
        tagQ->close();
    }
}

void AprilTag::link(dai::Node::Input& in, int /*linkType*/) {
    aprilTagNode->out.link(in);
}

dai::Node::Input& AprilTag::getInput(int /*linkType*/) {
    return aprilTagNode->inputImage;
}

vision_msgs::msg::Detection2DArray AprilTag::toDetection2DArray(const dai::AprilTags& tags, const std::string& frameId, const rclcpp::Time& stamp) {
    vision_msgs::msg::Detection2DArray msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frameId;
    msg.detections.reserve(tags.aprilTags.size());
    for(const auto& tag : tags.aprilTags) {
        vision_msgs::msg::Detection2D det;
        det.header = msg.header;
        const float minX = std::min({tag.topLeft.x, tag.topRight.x, tag.bottomRight.x, tag.bottomLeft.x});
        const float maxX = std::max({tag.topLeft.x, tag.topRight.x, tag.bottomRight.x, tag.bottomLeft.x});
        const float minY = std::min({tag.topLeft.y, tag.topRight.y, tag.bottomRight.y, tag.bottomLeft.y});
        const float maxY = std::max({tag.topLeft.y, tag.topRight.y, tag.bottomRight.y, tag.bottomLeft.y});
        det.bbox.center.position.x = 0.5 * (minX + maxX);
        det.bbox.center.position.y = 0.5 * (minY + maxY);
        det.bbox.size_x = maxX - minX;
        det.bbox.size_y = maxY - minY;

        vision_msgs::msg::ObjectHypothesisWithPose hyp;
        hyp.hypothesis.class_id = std::to_string(tag.id);
        hyp.hypothesis.score = tag.decisionMargin;
        det.results.push_back(hyp);
        msg.detections.push_back(det);
    }
    return msg;
}

void AprilTag::tagCB(const std::string& /*name*/, const std::shared_ptr<dai::ADatatype>& data) {
    if(!rclcpp::ok() || !detPub) return;
    if(auto tags = std::dynamic_pointer_cast<dai::AprilTags>(data)) {
        detPub->publish(toDetection2DArray(*tags, frameId, getROSNode()->get_clock()->now()));
    }
}

}  // namespace dai_nodes
}  // namespace depthai_ros_driver
