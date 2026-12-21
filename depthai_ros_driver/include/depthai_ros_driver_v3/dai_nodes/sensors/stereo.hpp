#pragma once

#include <memory>
#include <string>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/CameraFeatures.hpp"
#include "depthai_ros_driver_v3/dai_nodes/sensors/sensor_wrapper.hpp"

namespace dai {
class Pipeline;
class Device;
class MessageQueue;
class InputQueue;
class ADatatype;
class ImgFrame;
namespace node {
class ImageAlign;
class StereoDepth;
class NeuralDepth;
}  // namespace node
}  // namespace dai

namespace rclcpp {
class Node;
class Parameter;
}  // namespace rclcpp

namespace depthai_ros_driver {
namespace param_handlers {
class StereoParamHandler;
}

namespace dai_nodes {
namespace link_types {
enum class StereoLinkType { stereo, left, right, align };
};

namespace sensor_helpers {
class ImagePubliser;
}
class RGBD;
class StereoNodeWrapper {
   public:
    StereoNodeWrapper() {}
    std::shared_ptr<dai::node::StereoDepth> stereo;
    std::shared_ptr<dai::node::NeuralDepth> neuralDepth;
    auto getNode();
};

class Stereo : public BaseNode {
   public:
    explicit Stereo(const std::string& daiNodeName,
                    std::shared_ptr<rclcpp::Node> node,
                    std::shared_ptr<dai::Pipeline> pipeline,
                    std::shared_ptr<dai::Device> device,
                    bool rsCompat,
                    dai::CameraBoardSocket leftSocket = dai::CameraBoardSocket::CAM_B,
                    dai::CameraBoardSocket rightSocket = dai::CameraBoardSocket::CAM_C);
    ~Stereo();
    void setupQueues(std::shared_ptr<dai::Device> dvice) override;
    void updateParams(const std::vector<rclcpp::Parameter>& params) override;
    void link(dai::Node::Input& in, int linkType = 1) override;
    dai::Node::Input& getInput(int linkType = 0) override;
    void setNames() override;
    void setInOut(std::shared_ptr<dai::Pipeline> pipeline) override;
    void closeQueues() override;
    std::vector<std::shared_ptr<sensor_helpers::ImagePublisher>> getPublishers() override;
    std::shared_ptr<dai::node::StereoDepth> getUnderlyingNode();
    std::shared_ptr<dai::node::NeuralDepth> getNeuralDepthNode();
    bool isAligned();
    dai::CameraBoardSocket getSocketID();
    std::shared_ptr<SensorWrapper> getLeftSensor();
    std::shared_ptr<SensorWrapper> getRightSensor();
    int getWidth();
    int getHeight();

   private:
    void setupStereoQueue(std::shared_ptr<dai::Device> device);
    void setupLeftRectQueue(std::shared_ptr<dai::Device> device);
    void setupRightRectQueue(std::shared_ptr<dai::Device> device);
    void setupRectQueue(std::shared_ptr<dai::Device> device, dai::CameraFeatures& sensorInfo, std::shared_ptr<sensor_helpers::ImagePublisher> pub, bool isLeft);
    std::unique_ptr<BaseNode> createRectTracker(std::shared_ptr<dai::Pipeline> pipeline,
                                                const std::string& sensorName,
                                                dai::Node::Output& out,
                                                std::shared_ptr<sensor_helpers::ImagePublisher> pub);
    std::shared_ptr<sensor_helpers::ImagePublisher> stereoPub, leftRectPub, rightRectPub;
    StereoNodeWrapper stereoNodeWrapper;
    std::shared_ptr<dai::node::StereoDepth> stereoCamNode;
    std::shared_ptr<dai::node::NeuralDepth> neuralDepthNode;
    std::shared_ptr<dai::node::ImageAlign> alignNode;
    dai::Platform platform;
    std::unique_ptr<RGBD> rgbdNodeLeft, rgbdNodeRight;
    std::shared_ptr<SensorWrapper> left, right;
    std::unique_ptr<BaseNode> featureTrackerLeftR, featureTrackerRightR, nnNodeLeft, nnNodeRight;
    std::unique_ptr<param_handlers::StereoParamHandler> ph;
    std::shared_ptr<dai::MessageQueue> leftRectQ, rightRectQ;
    std::shared_ptr<dai::InputQueue> neuralControl;
    std::string stereoQName, leftRectQName, rightRectQName;
    dai::CameraFeatures leftSensInfo, rightSensInfo;
    bool aligned;
    dai::Node::Output* leftOut;
    dai::Node::Output* rightOut;
};

}  // namespace dai_nodes
}  // namespace depthai_ros_driver
