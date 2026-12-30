#pragma once

#include <depthai/modelzoo/Zoo.hpp>
#include <depthai/nn_archive/NNArchive.hpp>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/device/Device.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/DetectionNetwork.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai/pipeline/node/ObjectTracker.hpp"
#include "depthai_bridge/ImageConverter.hpp"
#include "depthai_bridge/ImgDetectionConverter.hpp"
#include "depthai_bridge/TrackDetectionConverter.hpp"
#include "depthai_ros_msgs/msg/track_detection2_d_array.hpp"
#include "depthai_ros_driver/dai_nodes/base_node.hpp"
#include "depthai_ros_driver/dai_nodes/nn/rotated_input.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/img_pub.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_helpers.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_wrapper.hpp"
#include "depthai_ros_driver/param_handlers/nn_param_handler.hpp"
#include "rclcpp/node.hpp"

namespace depthai_ros_driver {

namespace dai_nodes {
namespace nn {
class Detection : public BaseNode {
   public:
    /**
     * @brief      Constructor of the class Detection. Creates a DetectionNetwork node in the pipeline. Also creates an ImageManip node in the pipeline.
     *             The ImageManip node is used to resize the input frames to the size required by the DetectionNetwork node.
     *
     * @param[in]  daiNodeName  The dai node name
     * @param      node         The node
     * @param      pipeline     The pipeline
     */
    Detection(const std::string& daiNodeName,
              std::shared_ptr<rclcpp::Node> node,
              std::shared_ptr<dai::Pipeline> pipeline,
              const std::string& deviceName,
              bool rsCompat,
              dai_nodes::SensorWrapper& camNode,
              const dai::CameraBoardSocket& socket = dai::CameraBoardSocket::CAM_A)
        : BaseNode(daiNodeName, node, pipeline, deviceName, rsCompat) {
        RCLCPP_DEBUG(getLogger(), "Creating node %s", daiNodeName.c_str());
        setNames();
        detectionNode = pipeline->create<dai::node::DetectionNetwork>();
        ph = std::make_unique<param_handlers::NNParamHandler>(node, daiNodeName, deviceName, rsCompat, socket);
        ph->declareParams(detectionNode);
        const int degrees = node->get_parameter("driver.i_output_rotation_deg").as_int();
        auto nnArchivePath = ph->getParam<std::string>("i_nn_archive");
        if(!nnArchivePath.empty()) {
            if(!std::filesystem::exists(nnArchivePath)) {
                throw std::runtime_error("i_nn_archive path does not exist: " + nnArchivePath);
            }
            dai::NNArchive archive(nnArchivePath);
            if(degrees)
                detectionNode->setModelPath(nnArchivePath);
            else
                detectionNode->build(camNode.getUnderlyingNode(), archive);
        } else {
            dai::NNModelDescription description;
            description.model = ph->getParam<std::string>("i_nn_model");
            if(degrees)
                detectionNode->setFromModelZoo(description);
            else
                detectionNode->build(camNode.getUnderlyingNode(), description);
        }

        if(degrees) {
            rotatedInput = std::make_unique<nn_helpers::RotatedInput>(pipeline, camNode.getUnderlyingNode(), *detectionNode->neuralNetwork, degrees);
        }
        RCLCPP_DEBUG(getLogger(), "Node %s created", daiNodeName.c_str());
        setInOut(pipeline);
    }
    ~Detection() {
        closeQueues();
    };
    /**
     * @brief      Sets up the queues for the DetectionNetwork node and the ImageManip node. Also sets up the publishers for the DetectionNetwork node and the
     * ImageManip node.
     *
     * @param      device  The device
     */
    void setupQueues(std::shared_ptr<dai::Device> device) override {
        nnQ = detectionNode->out.createOutputQueue(ph->getParam<int>("i_max_q_size"), false);
        std::string socketName = getSocketName(static_cast<dai::CameraBoardSocket>(ph->getParam<int>("i_board_socket_id")));
        auto tfPrefix = getOpticalFrameName(socketName);

        detConverter = std::make_unique<depthai_bridge::ImgDetectionConverter>(
            rotatedInput ? rotatedInput->image->rotation.frame(tfPrefix) : tfPrefix, false, ph->getParam<bool>("i_get_base_device_timestamp"));
        detConverter->setUpdateRosBaseTimeOnToRosMsg(ph->getParam<bool>("i_update_ros_base_time_on_ros_msg"));
        rclcpp::PublisherOptions options;
        options.qos_overriding_options = rclcpp::QosOverridingOptions();
        detPub = getROSNode()->template create_publisher<vision_msgs::msg::Detection2DArray>("~/" + getName() + "/detections", 10, options);
        nnQ->addCallback(std::bind(&Detection::detectionCB, this, std::placeholders::_1, std::placeholders::_2));

        if(ph->getParam<bool>("i_enable_passthrough")) {
            utils::ImgConverterConfig convConf;
            convConf.getBaseDeviceTimestamp = ph->getParam<bool>("i_get_base_device_timestamp");
            convConf.tfPrefix = tfPrefix;
            convConf.updateROSBaseTimeOnRosMsg = ph->getParam<bool>("i_update_ros_base_time_on_ros_msg");

            utils::ImgPublisherConfig pubConf;
            pubConf.undistorted = bool(rotatedInput);
            pubConf.daiNodeName = getName();
            pubConf.topicName = "~/" + getName() + "/passthrough";
            pubConf.socket = static_cast<dai::CameraBoardSocket>(ph->getParam<int>("i_board_socket_id"));

            ptPub->setup(device, convConf, pubConf);
        }
        if(trackerNode) {
            trackQ = trackerNode->out.createOutputQueue(ph->getParam<int>("i_max_q_size"), false);
            const auto trackFrame = rotatedInput ? rotatedInput->image->rotation.frame(tfPrefix) : tfPrefix;
            trackConverter = std::make_unique<depthai_bridge::TrackDetectionConverter>(
                trackFrame, 1, 1, true, ph->getParam<float>("i_tracker_threshold"), ph->getParam<bool>("i_get_base_device_timestamp"));
            trackConverter->setUpdateRosBaseTimeOnToRosMsg(ph->getParam<bool>("i_update_ros_base_time_on_ros_msg"));
            trackPub = getROSNode()->template create_publisher<depthai_ros_msgs::msg::TrackDetection2DArray>("~/" + getName() + "/tracklets", 10, options);
            trackQ->addCallback(std::bind(&Detection::trackCB, this, std::placeholders::_1, std::placeholders::_2));
        }
    };
    /**
     * @brief      Links the input of the DetectionNetwork node to the output of the ImageManip node.
     *
     * @param[in]  in        The input of the DetectionNetwork node
     * @param[in]  linkType  The link type (not used)
     */
    void link(dai::Node::Input& in, int /*linkType*/) override {
        detectionNode->out.link(in);
    };
    /**
     * @brief      Gets the input of the DetectionNetwork node.
     *
     * @param[in]  linkType  The link type (not used)
     *
     * @return     The input of the DetectionNetwork node.
     */
    dai::Node::Input& getInput(int /*linkType*/) override {
        if(ph->getParam<bool>("i_disable_resize")) {
            return detectionNode->input;
        }
        return imageManip->inputImage;
    };

    void setNames() override {
        nnQName = getName() + "_nn";
        ptQName = getName() + "_pt";
    };
    /**
     * @brief      Sets the XLinkOut for the DetectionNetwork node and the ImageManip node. Additionally enables the passthrough.
     *
     * @param      pipeline  The pipeline
     */
    void setInOut(std::shared_ptr<dai::Pipeline> pipeline) override {
        if(ph->getParam<bool>("i_enable_passthrough")) {
            ptPub = setupOutput(pipeline, ptQName, &detectionNode->passthrough, false, {}, rotatedInput ? rotatedInput->image : nullptr);
        }
        if(ph->getParam<bool>("i_enable_object_tracker")) {
            trackerNode = pipeline->create<dai::node::ObjectTracker>();
            trackerNode->setTrackerType(utils::parseTrackerType(ph->getParam<std::string>("i_tracker_type")));
            trackerNode->setTrackerIdAssignmentPolicy(utils::parseTrackerIdAssignmentPolicy(ph->getParam<std::string>("i_tracker_id_assignment_policy")));
            const auto labels = ph->getParam<std::vector<int64_t>>("i_tracker_labels_to_track");
            if(!labels.empty()) {
                std::vector<uint32_t> trackLabels;
                trackLabels.reserve(labels.size());
                for(const auto l : labels) trackLabels.push_back(static_cast<uint32_t>(l));
                trackerNode->setDetectionLabelsToTrack(trackLabels);
            }
            detectionNode->passthrough.link(trackerNode->inputDetectionFrame);
            detectionNode->passthrough.link(trackerNode->inputTrackerFrame);
            detectionNode->out.link(trackerNode->inputDetections);
        }
    };
    /**
     * @brief      Closes the queues for the DetectionNetwork node and the passthrough.
     */
    void closeQueues() override {
        if(nnQ) nnQ->close();
        if(trackQ) trackQ->close();
        if(ptPub) ptPub->closeQueue();
    };

   private:
    std::unique_ptr<nn_helpers::RotatedInput> rotatedInput;
    /**
     * @brief      Callback for the DetectionNetwork node. Converts the ImgDetections to Detection2DArray and publishes it.
     *
     * @param[in]  name  The name of the stream
     * @param[in]  data  The DAI data
     */
    void detectionCB(const std::string& /*name*/, const std::shared_ptr<dai::ADatatype>& data) {
        auto inDet = std::dynamic_pointer_cast<dai::ImgDetections>(data);
        std::deque<vision_msgs::msg::Detection2DArray> deq;
        detConverter->toRosMsg(inDet, deq);
        while(deq.size() > 0) {
            auto currMsg = deq.front();
            detPub->publish(currMsg);
            deq.pop_front();
        }
    };
    void trackCB(const std::string& /*name*/, const std::shared_ptr<dai::ADatatype>& data) {
        auto inTrack = std::dynamic_pointer_cast<dai::Tracklets>(data);
        std::deque<depthai_ros_msgs::msg::TrackDetection2DArray> deq;
        trackConverter->toRosMsg(inTrack, deq);
        while(deq.size() > 0) {
            auto currMsg = deq.front();
            trackPub->publish(currMsg);
            deq.pop_front();
        }
    };
    std::unique_ptr<depthai_bridge::ImgDetectionConverter> detConverter;
    std::unique_ptr<depthai_bridge::TrackDetectionConverter> trackConverter;
    std::vector<std::string> labelNames;
    rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detPub;
    rclcpp::Publisher<depthai_ros_msgs::msg::TrackDetection2DArray>::SharedPtr trackPub;
    std::shared_ptr<sensor_helpers::ImagePublisher> ptPub;
    std::shared_ptr<dai::node::DetectionNetwork> detectionNode;
    std::shared_ptr<dai::node::ObjectTracker> trackerNode;
    std::shared_ptr<dai::node::ImageManip> imageManip;
    std::unique_ptr<param_handlers::NNParamHandler> ph;
    std::shared_ptr<dai::MessageQueue> nnQ, trackQ;
    std::string nnQName, ptQName;
};

}  // namespace nn
}  // namespace dai_nodes
}  // namespace depthai_ros_driver
