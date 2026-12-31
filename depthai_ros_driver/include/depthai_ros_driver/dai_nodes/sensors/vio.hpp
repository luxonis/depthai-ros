#pragma once

#include <array>
#include <mutex>

#include "depthai_ros_driver/dai_nodes/base_node.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_helpers.hpp"
#include "depthai_ros_msgs/srv/set_local_transform.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace dai {
class Pipeline;
class Device;
class ADatatype;
namespace node {
class BasaltVIO;
}  // namespace node
}  // namespace dai

namespace depthai_bridge {
class TransformDataConverter;
};

namespace rclcpp {
class Node;
class Parameter;
}  // namespace rclcpp
namespace tf2_ros {
class TransformBroadcaster;
}

namespace depthai_ros_driver {
namespace param_handlers {
class VioParamHandler;
}
namespace dai_nodes {
namespace link_types {
enum class VioLinkType { left, right, imu };
};
class SensorWrapper;
class Stereo;
class Imu;
class Vio : public BaseNode {
   public:
    explicit Vio(const std::string& daiNodeName,
                 std::shared_ptr<rclcpp::Node> node,
                 std::shared_ptr<dai::Pipeline> pipeline,
                 std::shared_ptr<dai::Device> device,
                 bool rsCompat,
                 SensorWrapper& left,
                 SensorWrapper& right,
                 Imu& imu);
    explicit Vio(const std::string& daiNodeName,
                 std::shared_ptr<rclcpp::Node> node,
                 std::shared_ptr<dai::Pipeline> pipeline,
                 std::shared_ptr<dai::Device> device,
                 bool rsCompat,
                 Stereo& stereo,
                 Imu& imu);
    ~Vio();
    void setupQueues(std::shared_ptr<dai::Device> device) override;
    void link(dai::Node::Input& in, int linkType = 0) override;
    dai::Node::Input& getInput(int linkType = 0) override;
    void setNames() override;
    void setInOut(std::shared_ptr<dai::Pipeline> pipeline) override;
    void closeQueues() override;
    std::shared_ptr<dai::node::BasaltVIO> getUnderlyingNode();

   private:
    std::unique_ptr<depthai_bridge::TransformDataConverter> odomConv;
    void transCB(const std::string& name, const std::shared_ptr<dai::ADatatype>& data);
    void resetOdometryCB(const std_srvs::srv::Trigger::Request::SharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res);
    void setPoseCB(const depthai_ros_msgs::srv::SetLocalTransform::Request::SharedPtr req, depthai_ros_msgs::srv::SetLocalTransform::Response::SharedPtr res);
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPub;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr posePub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pathPub;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resetOdomSrv;
    rclcpp::Service<depthai_ros_msgs::srv::SetLocalTransform>::SharedPtr setPoseSrv;
    std::shared_ptr<dai::node::BasaltVIO> vioNode;
    std::unique_ptr<param_handlers::VioParamHandler> ph;
    std::shared_ptr<dai::MessageQueue> transQ;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tfBr;
    std::string frameId, childFrameId;
    bool publishTf = true;
    bool publishPose = false;
    bool publishPath = false;
    size_t maxPathLength = 1000;
    std::array<double, 36> twistCov{};
    std::mutex pathMutex;
    nav_msgs::msg::Path pathMsg;
    dai::CameraBoardSocket socket;
};

}  // namespace dai_nodes
}  // namespace depthai_ros_driver
