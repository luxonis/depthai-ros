#include <gtest/gtest.h>

#include <cstdlib>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai/pipeline/node/Script.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/img_pub.hpp"
#include "rclcpp/rclcpp.hpp"

TEST(ImagePublisherLink, RawConsumersRemainUnencodedAndTransportCanSelectPackets) {
    const auto* deviceId = std::getenv("DEPTHAI_ROTATION_TEST_DEVICE");
    if(!deviceId) GTEST_SKIP() << "Set DEPTHAI_ROTATION_TEST_DEVICE; graph construction requires a device";
    auto device = std::make_shared<dai::Device>(dai::DeviceInfo(deviceId));
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    {
        auto node = std::make_shared<rclcpp::Node>("publisher_link_test", rclcpp::NodeOptions().context(context));
        node->declare_parameter("driver.i_output_rotation_deg", 0);
        for(bool encode : {false, true}) {
            SCOPED_TRACE(encode);
            auto pipeline = std::make_shared<dai::Pipeline>(device);
            auto source = pipeline->create<dai::node::ImageManip>();
            auto raw = pipeline->create<dai::node::Script>();
            auto image = pipeline->create<dai::node::Script>();
            auto transport = pipeline->create<dai::node::Script>();
            depthai_ros_driver::utils::VideoEncoderConfig config;
            config.enabled = encode;
            depthai_ros_driver::dai_nodes::sensor_helpers::ImagePublisher publisher(node, pipeline, "test", &source->out, false, false, config);
            publisher.link(raw->inputs["in"]);
            publisher.linkImage(image->inputs["in"]);
            publisher.linkEncoded(transport->inputs["in"]);

            const auto connections = pipeline->getConnections();
            auto sourceOf = [&](dai::Node::Id input) {
                for(const auto& connection : connections) {
                    if(connection.inputId == input) return connection.outputId;
                }
                ADD_FAILURE() << "Missing connection for input node " << input;
                return dai::Node::Id(-1);
            };
            EXPECT_EQ(sourceOf(raw->id), source->id);
            EXPECT_EQ(sourceOf(image->id), source->id);
            if(encode) {
                const auto encoder = sourceOf(transport->id);
                EXPECT_NE(encoder, source->id);
                EXPECT_EQ(sourceOf(encoder), source->id);
            } else {
                EXPECT_EQ(sourceOf(transport->id), source->id);
            }
        }
    }
    context->shutdown("test complete");
}
