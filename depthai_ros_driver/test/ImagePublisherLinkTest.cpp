#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <opencv2/imgcodecs.hpp>
#include <thread>
#include <utility>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai/pipeline/node/Script.hpp"
#include "depthai_ros_driver_v3/dai_nodes/sensors/img_pub.hpp"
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
        for(const auto& [encode, inputIsNV12] : {std::pair{false, false}, std::pair{true, false}, std::pair{true, true}}) {
            SCOPED_TRACE(encode);
            SCOPED_TRACE(inputIsNV12);
            auto pipeline = std::make_shared<dai::Pipeline>(device);
            auto source = pipeline->create<dai::node::ImageManip>();
            if(inputIsNV12) source->initialConfig->setFrameType(dai::ImgFrame::Type::NV12);
            auto raw = pipeline->create<dai::node::Script>();
            auto image = pipeline->create<dai::node::Script>();
            auto transport = pipeline->create<dai::node::Script>();
            depthai_ros_driver::utils::VideoEncoderConfig config;
            config.enabled = encode;
            depthai_ros_driver::dai_nodes::sensor_helpers::ImagePublisher publisher(
                node, pipeline, "test", &source->out, false, false, config, nullptr, false, inputIsNV12);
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
                const auto encoderInput = sourceOf(encoder);
                if(device->getPlatform() == dai::Platform::RVC4 && !inputIsNV12) {
                    EXPECT_NE(encoderInput, source->id);
                    EXPECT_EQ(sourceOf(encoderInput), source->id);
                } else {
                    EXPECT_EQ(encoderInput, source->id);
                }
            } else {
                EXPECT_EQ(sourceOf(transport->id), source->id);
            }
        }
    }
    context->shutdown("test complete");
}

TEST(ImagePublisherLink, Rvc4DisparityEncodingPreservesValuesAndRawConsumers) {
    const auto* deviceId = std::getenv("DEPTHAI_ROTATION_TEST_DEVICE");
    if(!deviceId) GTEST_SKIP() << "Select a device explicitly";
    std::this_thread::sleep_for(std::chrono::seconds(3));
    auto device = std::make_shared<dai::Device>(dai::DeviceInfo(deviceId));
    if(device->getPlatform() != dai::Platform::RVC4) GTEST_SKIP() << "RVC4 disparity encoding regression";
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    {
        auto node = std::make_shared<rclcpp::Node>("disparity_encoder_test", rclcpp::NodeOptions().context(context));
        auto pipeline = std::make_shared<dai::Pipeline>(device);
        constexpr int width = 640, height = 384, padding = 8;
        auto source = pipeline->create<dai::node::Script>();
        source->setScript("while True:\n    node.io['out'].send(node.io['in'].get())\n");
        auto input = source->inputs["in"].createInputQueue();
        auto raw = pipeline->create<dai::node::Script>();
        raw->setScript("while True:\n    node.io['out'].send(node.io['in'].get())\n");
        auto transport = pipeline->create<dai::node::Script>();
        transport->setScript("while True:\n    node.io['out'].send(node.io['in'].get())\n");
        depthai_ros_driver::utils::VideoEncoderConfig encoding;
        encoding.enabled = true;
        encoding.quality = 100;
        depthai_ros_driver::dai_nodes::sensor_helpers::ImagePublisher publisher(node, pipeline, "test", &source->outputs["out"], true, false, encoding);
        depthai_ros_driver::utils::ImgConverterConfig converter;
        converter.tfPrefix = "left_optical";
        converter.isStereo = converter.lowBandwidth = converter.outputDisparity = true;
        depthai_ros_driver::utils::ImgPublisherConfig config;
        config.width = width;
        config.height = height;
        config.socket = dai::CameraBoardSocket::CAM_B;
        config.topicName = "/test_disparity";
        config.publishCompressed = true;
        publisher.setup(device, converter, config);
        publisher.linkImage(raw->inputs["in"]);
        publisher.linkEncoded(transport->inputs["in"]);
        auto rawQueue = raw->outputs["out"].createOutputQueue();
        auto encodedQueue = transport->outputs["out"].createOutputQueue();
        pipeline->start();
        // Cover every RAW16 value, saturation and padded input rows. The
        // independent per-pixel reference is compared with the decoded JPEG.
        cv::Mat storage(height, width + padding, CV_16UC1, cv::Scalar(12345));
        cv::Mat pixels = storage(cv::Rect(0, 0, width, height));
        cv::Mat expected(height, width, CV_8UC1);
        for(int y = 0; y < height; ++y) {
            for(int x = 0; x < width; ++x) {
                pixels.at<uint16_t>(y, x) = (y * width + x) % 65536;
                expected.at<uint8_t>(y, x) = std::min(255, int(pixels.at<uint16_t>(y, x)) / 64);
            }
        }
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setType(dai::ImgFrame::Type::RAW16);
        frame->setWidth(width);
        frame->setHeight(height);
        frame->setStride(pixels.step);
        frame->transformation = dai::ImgTransformation(width, height);
        frame->setData(std::vector<uint8_t>(storage.data, storage.data + storage.total() * storage.elemSize()));
        frame->setSequenceNum(17);
        frame->setTimestamp(std::chrono::steady_clock::now());
        input->send(frame);
        bool timedOut = false;
        const auto original = rawQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        ASSERT_FALSE(timedOut);
        ASSERT_NE(original, nullptr);
        EXPECT_EQ(original->getType(), dai::ImgFrame::Type::RAW16);
        EXPECT_EQ(cv::norm(original->getFrame(), pixels, cv::NORM_INF), 0);
        const auto encoded = encodedQueue->get<dai::EncodedFrame>(std::chrono::seconds(10), timedOut);
        ASSERT_FALSE(timedOut);
        ASSERT_NE(encoded, nullptr);
        EXPECT_EQ(encoded->getTimestamp(), original->getTimestamp());
        auto bytes = encoded->getData();
        cv::Mat decoded = cv::imdecode(cv::Mat(1, bytes.size(), CV_8UC1, bytes.data()), cv::IMREAD_GRAYSCALE);
        ASSERT_EQ(decoded.size(), expected.size());
        EXPECT_LT(cv::norm(decoded, expected, cv::NORM_INF), 4);
        pipeline->stop();
        pipeline->wait();
    }
    context->shutdown("test complete");
}

TEST(ImagePublisherLink, RejectsVideoCodecsWhenRawDecodingIsRequested) {
    const auto* deviceId = std::getenv("DEPTHAI_ROTATION_TEST_DEVICE");
    if(!deviceId) GTEST_SKIP() << "Select a device explicitly";
    std::this_thread::sleep_for(std::chrono::seconds(3));
    auto device = std::make_shared<dai::Device>(dai::DeviceInfo(deviceId));
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    {
        auto node = std::make_shared<rclcpp::Node>("video_decode_config_test", rclcpp::NodeOptions().context(context));
        for(auto profile : {dai::VideoEncoderProperties::Profile::H264_BASELINE, dai::VideoEncoderProperties::Profile::H265_MAIN}) {
            auto pipeline = std::make_shared<dai::Pipeline>(device);
            auto source = pipeline->create<dai::node::ImageManip>();
            depthai_ros_driver::utils::VideoEncoderConfig encoding;
            encoding.enabled = true;
            encoding.profile = profile;
            depthai_ros_driver::dai_nodes::sensor_helpers::ImagePublisher publisher(node, pipeline, "test", &source->out, true, false, encoding);
            depthai_ros_driver::utils::ImgPublisherConfig publication;
            publication.publishCompressed = false;
            EXPECT_THROW(publisher.setup(device, {}, publication), std::invalid_argument);
        }
    }
    context->shutdown("test complete");
}

TEST(ImagePublisherLink, DropsCorruptJpegAndContinuesPublishingValidFrames) {
    const auto* deviceId = std::getenv("DEPTHAI_ROTATION_TEST_DEVICE");
    if(!deviceId) GTEST_SKIP() << "Select a device explicitly";
    std::this_thread::sleep_for(std::chrono::seconds(3));
    auto device = std::make_shared<dai::Device>(dai::DeviceInfo(deviceId));
    rclcpp::init(0, nullptr);
    {
        auto node = std::make_shared<rclcpp::Node>("decode_error_test");
        auto pipeline = std::make_shared<dai::Pipeline>(device);
        auto source = pipeline->create<dai::node::ImageManip>();
        depthai_ros_driver::utils::VideoEncoderConfig encoding;
        encoding.enabled = true;
        depthai_ros_driver::dai_nodes::sensor_helpers::ImagePublisher publisher(node, pipeline, "jpeg", &source->out, true, false, encoding);
        depthai_ros_driver::utils::ImgConverterConfig converter;
        converter.tfPrefix = "optical";
        converter.lowBandwidth = true;
        converter.encoding = dai::ImgFrame::Type::NV12;
        depthai_ros_driver::utils::ImgPublisherConfig config;
        config.width = 64;
        config.height = 48;
        config.topicName = "/jpeg_test";
        config.socket = dai::CameraBoardSocket::CAM_A;
        config.lazyPub = false;
        publisher.setup(device, converter, config);
        int count = 0;
        auto subscription = node->create_subscription<sensor_msgs::msg::Image>("/jpeg_test/image_raw", 10, [&](sensor_msgs::msg::Image::ConstSharedPtr msg) {
            ++count;
            EXPECT_EQ(msg->width, 64u);
            EXPECT_EQ(msg->height, 48u);
            EXPECT_EQ(msg->data.size(), 64u * 48u * 3u);
        });
        auto frame = std::make_shared<dai::EncodedFrame>();
        frame->setTimestamp(std::chrono::steady_clock::now());
        frame->setProfile(dai::EncodedFrame::Profile::JPEG);
        frame->transformation = dai::ImgTransformation(64, 48, {{{40, 0, 32}, {0, 40, 24}, {0, 0, 1}}});
        frame->setData(std::vector<uint8_t>{0, 1, 2, 3});
        EXPECT_NO_THROW(publisher.publish(frame));
        std::vector<uint8_t> jpeg;
        EXPECT_TRUE(cv::imencode(".jpg", cv::Mat(48, 64, CV_8UC3, cv::Scalar::all(128)), jpeg));
        frame->setData(jpeg);
        EXPECT_NO_THROW(publisher.publish(frame));
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while(count < 1 && std::chrono::steady_clock::now() < deadline) {
            rclcpp::spin_some(node);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        EXPECT_EQ(count, 1);
    }
    rclcpp::shutdown();
}
