#pragma once

#include <memory>
#include <string>

#include "depthai/pipeline/datatype/AprilTags.hpp"
#include "depthai_ros_driver/dai_nodes/base_node.hpp"
#include "rclcpp/publisher.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace dai {
class Pipeline;
class Device;
class MessageQueue;
class ADatatype;
namespace node {
class AprilTag;
}  // namespace node
}  // namespace dai

namespace depthai_ros_driver {
namespace dai_nodes {
class SensorWrapper;

class AprilTag : public BaseNode {
   public:
    AprilTag(const std::string& daiNodeName,
             std::shared_ptr<rclcpp::Node> node,
             std::shared_ptr<dai::Pipeline> pipeline,
             const std::string& deviceName,
             bool rsCompat,
             SensorWrapper& sensor);
    ~AprilTag() override;

    void setupQueues(std::shared_ptr<dai::Device> device) override;
    void setNames() override;
    void setInOut(std::shared_ptr<dai::Pipeline> pipeline) override;
    void closeQueues() override;
    void link(dai::Node::Input& in, int linkType = 0) override;
    dai::Node::Input& getInput(int linkType = 0) override;

    static vision_msgs::msg::Detection2DArray toDetection2DArray(const dai::AprilTags& tags, const std::string& frameId, const rclcpp::Time& stamp);

   private:
    void tagCB(const std::string& name, const std::shared_ptr<dai::ADatatype>& data);
    std::shared_ptr<dai::node::AprilTag> aprilTagNode;
    std::shared_ptr<dai::MessageQueue> tagQ;
    rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr detPub;
    std::string frameId;
    int maxQSize = 8;
    std::string qosReliability = "RELIABLE";
};

}  // namespace dai_nodes
}  // namespace depthai_ros_driver
