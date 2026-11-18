#pragma once

#include <memory>
#include <string>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/pipeline/Node.hpp"
#include "depthai_ros_driver/utils.hpp"
#include "rclcpp/logger.hpp"

namespace dai {
class Pipeline;
class Device;
namespace node {
class VideoEncoder;
}  // namespace node
}  // namespace dai

namespace rclcpp {
class Node;
class Parameter;
}  // namespace rclcpp

namespace depthai_ros_driver {
namespace dai_nodes {
namespace sensor_helpers {
class ImagePublisher;
class OutputRotation;
struct VideoEncoderConfig;
}  // namespace sensor_helpers
class BaseNode {
   public:
    /**
     * @brief      Constructor of the class BaseNode. Creates a node in the pipeline.
     *
     * @param[in]  daiNodeName  The dai node name
     * @param      node         The node
     * @param      pipeline     The pipeline
     * @param      device       The device
     */
    BaseNode(const std::string& daiNodeName,
             std::shared_ptr<rclcpp::Node> node,
             std::shared_ptr<dai::Pipeline> pipeline,
             std::string deviceName,
             bool rsCompatibility);
    virtual ~BaseNode();
    virtual void updateParams(const std::vector<rclcpp::Parameter>& params);
    virtual void link(dai::Node::Input& in, int linkType = 0);
    virtual dai::Node::Input& getInput(int linkType = 0);
    virtual dai::Node::Input& getInputByName(const std::string& name = "");
    virtual std::vector<std::shared_ptr<sensor_helpers::ImagePublisher>> getPublishers();
    virtual void setupQueues(std::shared_ptr<dai::Device> device) = 0;
    /**
     * @brief      Sets the names of the queues.
     */
    virtual void setNames() = 0;
    /**
     * @brief      Link inputs and outputs.
     *
     * @param      pipeline  The pipeline
     */
    virtual void setInOut(std::shared_ptr<dai::Pipeline> pipeline) = 0;
    std::shared_ptr<sensor_helpers::ImagePublisher> setupOutput(std::shared_ptr<dai::Pipeline> pipeline,
                                                                const std::string& qName,
                                                                dai::Node::Output* out,
                                                                bool isSynced = false,
                                                                const utils::VideoEncoderConfig& encoderConfig = {});
    std::shared_ptr<sensor_helpers::ImagePublisher> setupOutput(std::shared_ptr<dai::Pipeline> pipeline,
                                                                const std::string& qName,
                                                                dai::Node::Output* out,
                                                                bool isSynced,
                                                                const utils::VideoEncoderConfig& encoderConfig,
                                                                std::shared_ptr<sensor_helpers::OutputRotation> inputRotation);
    virtual void closeQueues() = 0;

    void setNodeName(const std::string& daiNodeName);
    void setROSNodePointer(std::shared_ptr<rclcpp::Node> node);
    /**
     * @brief      Gets the ROS node pointer.
     *
     * @return     The ROS node pointer.
     */
    std::shared_ptr<rclcpp::Node> getROSNode();
    /**
     * @brief      Gets the name of the node.
     *
     * @return     The name.
     */
    std::string getName();
    /**
     * @brief    Append the configured TF prefix to frameName.
     *
     * @param[in]  frameName  The frame name
     */
    std::string getFrameName(const std::string& frameName = "");
    /**
     * @brief    Append the configured frame prefix and optical frame suffix to frameName.
     *
     * @param[in]  frameName  The frame name
     */
    std::string getOpticalFrameName(const std::string& frameName = "");
    bool ipcEnabled();
    std::string getSocketName(dai::CameraBoardSocket socket);
    std::string getDeviceName();
    bool rsCompatibilityMode();
    rclcpp::Logger getLogger();

   private:
    std::string getFramePrefix();

    std::shared_ptr<rclcpp::Node> baseNode;

    std::shared_ptr<dai::Pipeline> pipeline;
    std::string deviceName;
    std::string baseDAINodeName;
    bool intraProcessEnabled;
    bool rsCompat;
    rclcpp::Logger logger;
};
}  // namespace dai_nodes
}  // namespace depthai_ros_driver
