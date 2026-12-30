#pragma once

#include <algorithm>
#include <depthai/nn_archive/NNArchive.hpp>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>

#include "camera_info_manager/camera_info_manager.hpp"
#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/device/Device.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/ObjectTracker.hpp"
#include "depthai/pipeline/node/SpatialDetectionNetwork.hpp"
#include "depthai_bridge/ImageConverter.hpp"
#include "depthai_bridge/SpatialDetectionConverter.hpp"
#include "depthai_bridge/TrackSpatialDetectionConverter.hpp"
#include "depthai_ros_msgs/msg/track_detection2_d_array.hpp"
#include "depthai_ros_driver/dai_nodes/base_node.hpp"
#include "depthai_ros_driver/dai_nodes/nn/nn_helpers.hpp"
#include "depthai_ros_driver/dai_nodes/nn/rotated_input.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/img_pub.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_helpers.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_wrapper.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/stereo.hpp"
#include "depthai_ros_driver/param_handlers/base_param_handler.hpp"
#include "depthai_ros_driver/param_handlers/nn_param_handler.hpp"
#include "rclcpp/node.hpp"

namespace depthai_ros_driver {
namespace dai_nodes {
namespace nn {
class SpatialDetection : public BaseNode {
   public:
    SpatialDetection(const std::string& daiNodeName,
                     std::shared_ptr<rclcpp::Node> node,
                     std::shared_ptr<dai::Pipeline> pipeline,
                     const std::string& deviceName,
                     bool rsCompat,
                     SensorWrapper& camNode,
                     Stereo& stereoNode,
                     const dai::CameraBoardSocket& socket = dai::CameraBoardSocket::CAM_A)
        : BaseNode(daiNodeName, node, pipeline, deviceName, rsCompat) {
        RCLCPP_DEBUG(getLogger(), "Creating node %s", daiNodeName.c_str());
        setNames();
        spatialNode = pipeline->create<dai::node::SpatialDetectionNetwork>();
        ph = std::make_unique<param_handlers::NNParamHandler>(node, daiNodeName, deviceName, rsCompat, socket);
        ph->declareParams(spatialNode);
        const int degrees = node->get_parameter("driver.i_output_rotation_deg").as_int();
        auto nnArchivePath = ph->getParam<std::string>("i_nn_archive");
        if(!nnArchivePath.empty()) {
            if(!std::filesystem::exists(nnArchivePath)) {
                throw std::runtime_error("i_nn_archive path does not exist: " + nnArchivePath);
            }
            dai::NNArchive archive(nnArchivePath);
            if(degrees)
                spatialNode->setModelPath(nnArchivePath);
            else
                spatialNode->build(camNode.getUnderlyingNode(), stereoNode.getUnderlyingNode(), archive);
        } else {
            dai::NNModelDescription description;
            description.model = ph->getParam<std::string>("i_nn_model");
            if(degrees)
                spatialNode->setFromModelZoo(description);
            else
                spatialNode->build(camNode.getUnderlyingNode(), stereoNode.getUnderlyingNode(), description);
        }
        // SDK build() creates a separate alignment node for native inference.
        // Apply the same backend setting used by stereo and rotated inputs.
        if(spatialNode->depthAlign) {
            (*spatialNode->depthAlign)->setRunOnHost(ph->getOtherNodeParam<bool>(stereoNode.getName(), "i_run_align_on_host"));
        }
        if(degrees) {
            rotatedInput = std::make_unique<nn_helpers::RotatedInput>(pipeline, camNode.getUnderlyingNode(), *spatialNode->neuralNetwork, degrees, true);
            // RVC2 performs stereo alignment internally. ImageAlign rejects a
            // second alignment to the same camera, even for a different NN crop.
            // Keep the depth's own transformation so spatial ROIs can be mapped
            // between the rotated depth and NN crops without resampling depth.
            const auto nativeSocket =
                stereoNode.isAligned() ? stereoNode.getSocketID() : pipeline->getDefaultDevice()->readCalibration().getStereoRightCameraId();
            const bool alreadyAligned = pipeline->getDefaultDevice()->getPlatform() == dai::Platform::RVC2 && nativeSocket == camNode.getSocketID();
            const int width = std::max(ph->getOtherNodeParam<int>(stereoNode.getName(), "i_width"), ph->getOtherNodeParam<int>(camNode.getName(), "i_width"));
            const int height =
                std::max(ph->getOtherNodeParam<int>(stereoNode.getName(), "i_height"), ph->getOtherNodeParam<int>(camNode.getName(), "i_height"));
            rotatedInput->linkDepth(pipeline,
                                    *spatialNode,
                                    *stereoNode.getUnderlyingNode(),
                                    alreadyAligned,
                                    width,
                                    height,
                                    ph->getOtherNodeParam<bool>(stereoNode.getName(), "i_run_align_on_host"));
        }
        RCLCPP_DEBUG(getLogger(), "Node %s created", daiNodeName.c_str());
        setInOut(pipeline);
    }
    ~SpatialDetection() = default;
    void setupQueues(std::shared_ptr<dai::Device> device) override {
        nnQ = spatialNode->out.createOutputQueue(ph->getParam<int>("i_max_q_size"), false);
        std::string socketName = getSocketName(ph->getSocketID());
        auto tfPrefix = getOpticalFrameName(socketName);
        detConverter = std::make_unique<depthai_bridge::SpatialDetectionConverter>(
            rotatedInput ? rotatedInput->image->rotation.frame(tfPrefix) : tfPrefix, false, ph->getParam<bool>("i_get_base_device_timestamp"));
        detConverter->setUpdateRosBaseTimeOnToRosMsg(ph->getParam<bool>("i_update_ros_base_time_on_ros_msg"));
        nnQCBID = nnQ->addCallback(std::bind(&SpatialDetection::spatialCB, this, std::placeholders::_1, std::placeholders::_2));
        rclcpp::PublisherOptions options;
        options.qos_overriding_options = rclcpp::QosOverridingOptions();
        detPub = getROSNode()->template create_publisher<vision_msgs::msg::Detection3DArray>("~/" + getName() + "/spatial_detections", 10, options);

        if(ph->getParam<bool>("i_enable_passthrough")) {
            utils::ImgConverterConfig convConf;
            convConf.tfPrefix = tfPrefix;
            convConf.getBaseDeviceTimestamp = ph->getParam<bool>("i_get_base_device_timestamp");
            convConf.updateROSBaseTimeOnRosMsg = ph->getParam<bool>("i_update_ros_base_time_on_ros_msg");

            utils::ImgPublisherConfig pubConf;
            pubConf.undistorted = bool(rotatedInput);
            pubConf.daiNodeName = getName();
            pubConf.topicName = "~/" + getName() + "/passthrough";
            pubConf.socket = static_cast<dai::CameraBoardSocket>(ph->getParam<int>("i_board_socket_id"));

            ptPub->setup(device, convConf, pubConf);
        }

        if(ph->getParam<bool>("i_enable_passthrough_depth")) {
            dai::CameraBoardSocket socket = static_cast<dai::CameraBoardSocket>(ph->getOtherNodeParam<int>("stereo", "i_board_socket_id"));
            if(rotatedInput)
                socket = ph->getSocketID();
            else
                tfPrefix = getOpticalFrameName(
                    ph->getOtherNodeParam<std::string>(sensor_helpers::getNodeName(getROSNode(), sensor_helpers::NodeNameEnum::Stereo), "i_socket_name"));
            utils::ImgConverterConfig convConf;
            convConf.tfPrefix = tfPrefix;
            convConf.getBaseDeviceTimestamp = ph->getParam<bool>("i_get_base_device_timestamp");
            convConf.updateROSBaseTimeOnRosMsg = ph->getParam<bool>("i_update_ros_base_time_on_ros_msg");

            utils::ImgPublisherConfig pubConf;
            pubConf.width = ph->getOtherNodeParam<int>(sensor_helpers::getNodeName(getROSNode(), sensor_helpers::NodeNameEnum::Stereo), "i_width");
            pubConf.height = ph->getOtherNodeParam<int>(sensor_helpers::getNodeName(getROSNode(), sensor_helpers::NodeNameEnum::Stereo), "i_height");
            pubConf.undistorted = true;
            pubConf.daiNodeName = getName();
            pubConf.topicName = "~/" + getName() + "/passthrough_depth";
            pubConf.socket = socket;

            ptDepthPub->setup(device, convConf, pubConf);
        }
        if(trackerNode) {
            trackQ = trackerNode->out.createOutputQueue(ph->getParam<int>("i_max_q_size"), false);
            const auto trackFrame = rotatedInput ? rotatedInput->image->rotation.frame(tfPrefix) : tfPrefix;
            trackConverter = std::make_unique<depthai_bridge::TrackSpatialDetectionConverter>(
                trackFrame, 1, 1, true, ph->getParam<float>("i_tracker_threshold"), ph->getParam<bool>("i_get_base_device_timestamp"));
            trackConverter->setUpdateRosBaseTimeOnToRosMsg(ph->getParam<bool>("i_update_ros_base_time_on_ros_msg"));
            trackPub = getROSNode()->template create_publisher<depthai_ros_msgs::msg::TrackDetection2DArray>("~/" + getName() + "/tracklets", 10, options);
            trackQ->addCallback(std::bind(&SpatialDetection::trackCB, this, std::placeholders::_1, std::placeholders::_2));
        }
    };
    void link(dai::Node::Input& in, int /*linkType = 0*/) override {
        spatialNode->out.link(in);
    };
    dai::Node::Input& getInput(int linkType = 0) override {
        if(linkType == static_cast<int>(nn_helpers::link_types::SpatialNNLinkType::input)) {
            return spatialNode->input;
        } else {
            return spatialNode->inputDepth;
        }
    };
    void setNames() override {
        nnQName = getName() + "_nn";
        ptQName = getName() + "_pt";
        ptDepthQName = getName() + "_pt_depth";
    };
    void setInOut(std::shared_ptr<dai::Pipeline> pipeline) override {
        if(ph->getParam<bool>("i_enable_passthrough")) {
            ptPub = setupOutput(pipeline, ptQName, &spatialNode->passthrough, false, {}, rotatedInput ? rotatedInput->image : nullptr);
        }
        if(ph->getParam<bool>("i_enable_passthrough_depth")) {
            ptDepthPub = setupOutput(pipeline, ptDepthQName, &spatialNode->passthroughDepth, false, {}, rotatedInput ? rotatedInput->depth : nullptr);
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
            spatialNode->passthrough.link(trackerNode->inputDetectionFrame);
            spatialNode->passthrough.link(trackerNode->inputTrackerFrame);
            spatialNode->out.link(trackerNode->inputDetections);
        }
    };
    void closeQueues() override {
        if(nnQ) {
            nnQ->removeCallback(nnQCBID);
            nnQ->close();
        }
        if(trackQ) trackQ->close();
        if(ptPub) ptPub->closeQueue();
        if(ptDepthPub) ptDepthPub->closeQueue();
    };

   private:
    std::unique_ptr<nn_helpers::RotatedInput> rotatedInput;
    void spatialCB(const std::string& /*name*/, const std::shared_ptr<dai::ADatatype>& data) {
        if(rclcpp::ok()) {
            auto inDet = std::dynamic_pointer_cast<dai::SpatialImgDetections>(data);
            std::deque<vision_msgs::msg::Detection3DArray> deq;
            detConverter->toRosVisionMsg(inDet, deq);
            while(deq.size() > 0) {
                auto currMsg = deq.front();
                detPub->publish(currMsg);
                deq.pop_front();
            }
        }
    };
    void trackCB(const std::string& /*name*/, const std::shared_ptr<dai::ADatatype>& data) {
        if(rclcpp::ok()) {
            auto inTrack = std::dynamic_pointer_cast<dai::Tracklets>(data);
            std::deque<depthai_ros_msgs::msg::TrackDetection2DArray> deq;
            trackConverter->toRosMsg(inTrack, deq);
            while(deq.size() > 0) {
                auto currMsg = deq.front();
                trackPub->publish(currMsg);
                deq.pop_front();
            }
        }
    };
    std::unique_ptr<depthai_bridge::SpatialDetectionConverter> detConverter;
    std::unique_ptr<depthai_bridge::TrackSpatialDetectionConverter> trackConverter;
    std::vector<std::string> labelNames;
    rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr detPub;
    rclcpp::Publisher<depthai_ros_msgs::msg::TrackDetection2DArray>::SharedPtr trackPub;
    std::shared_ptr<depthai_bridge::ImageConverter> ptImageConverter, ptDepthImageConverter;
    std::shared_ptr<sensor_helpers::ImagePublisher> ptPub, ptDepthPub;
    std::shared_ptr<camera_info_manager::CameraInfoManager> ptInfoMan, ptDepthInfoMan;
    std::shared_ptr<dai::node::SpatialDetectionNetwork> spatialNode;
    std::shared_ptr<dai::node::ObjectTracker> trackerNode;
    std::shared_ptr<dai::node::ImageManip> imageManip;
    std::unique_ptr<param_handlers::NNParamHandler> ph;
    std::shared_ptr<dai::MessageQueue> nnQ, trackQ;
    std::shared_ptr<dai::node::XLinkOut> xoutNN, xoutPT, xoutPTDepth;
    std::string nnQName, ptQName, ptDepthQName;
    int nnQCBID;
};

}  // namespace nn
}  // namespace dai_nodes
}  // namespace depthai_ros_driver
