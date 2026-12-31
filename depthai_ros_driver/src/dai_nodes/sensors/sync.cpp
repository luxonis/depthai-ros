#include "depthai_ros_driver/dai_nodes/sensors/sync.hpp"

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/node/Sync.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/img_pub.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_helpers.hpp"
#include "depthai_ros_driver/param_handlers/sync_param_handler.hpp"

namespace depthai_ros_driver {
namespace dai_nodes {

Sync::Sync(
    const std::string& daiNodeName, std::shared_ptr<rclcpp::Node> node, std::shared_ptr<dai::Pipeline> pipeline, const std::string& deviceName, bool rsCompat)
    : BaseNode(daiNodeName, node, pipeline, deviceName, rsCompat) {
    syncNode = pipeline->create<dai::node::Sync>();
    paramHandler = std::make_unique<param_handlers::SyncParamHandler>(node, daiNodeName, deviceName, rsCompat);
    paramHandler->declareParams(syncNode);
    setNames();
    setInOut(pipeline);
}

Sync::~Sync() = default;

void Sync::setNames() {
    syncOutputName = getName() + "_out";
}
void Sync::setInOut(std::shared_ptr<dai::Pipeline> /* pipeline */) {}

void Sync::setupQueues(std::shared_ptr<dai::Device> /* device */) {
    outQueue = syncNode->out.createOutputQueue(8, false);
    outQueue->addCallback([this](const std::shared_ptr<dai::ADatatype>& in) {
        auto group = std::dynamic_pointer_cast<dai::MessageGroup>(in);
        if(group) {
            bool firstMsg = true;
            rclcpp::Time timestamp;
            for(auto& msg : *group) {
                // find publisher by message namespace
                for(auto& pub : publishers) {
                    if(pub->getQueueName() == msg.first) {
                        if(!pub->shouldPublish()) continue;
                        try {
                            auto data = pub->convertData(msg.second);
                            if(firstMsg) {
                                timestamp = data->info->header.stamp;
                                firstMsg = false;
                            }
                            pub->publish(std::move(data), timestamp);
                        } catch(const std::exception& error) {
                            RCLCPP_WARN_THROTTLE(
                                getROSNode()->get_logger(), *getROSNode()->get_clock(), 5000, "Dropping invalid synchronized image: %s", error.what());
                        }
                    }
                }
            }
        }
    });
}

void Sync::link(dai::Node::Input& in, int /* linkType */) {
    syncNode->out.link(in);
}

dai::Node::Input& Sync::getInputByName(const std::string& name) {
    syncNode->inputs[name].setBlocking(false);
    return syncNode->inputs[name];
}

void Sync::closeQueues() {
    outQueue->close();
}

void Sync::addPublishers(const std::vector<std::shared_ptr<sensor_helpers::ImagePublisher>>& pubs) {
    for(auto& pub : pubs) {
        pub->linkEncoded(getInputByName(pub->getQueueName()));
    }
    publishers.insert(publishers.end(), pubs.begin(), pubs.end());
}

}  // namespace dai_nodes
}  // namespace depthai_ros_driver
