#pragma once

#include <string>

#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/datatype/ADatatype.hpp"
#include "depthai_ros_driver/utils.hpp"
#include "ffmpeg_image_transport_msgs/msg/ffmpeg_packet.hpp"
#include "image_transport/camera_publisher.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace dai {
class Device;
class Pipeline;
class MessageQueue;
namespace node {
class VideoEncoder;
class XLinkOut;
}  // namespace node
}  // namespace dai

namespace depthai_bridge {
class ImageConverter;
}
namespace rclcpp {
class Logger;
class Node;
}  // namespace rclcpp

namespace camera_info_manager {
class CameraInfoManager;
}
namespace depthai_ros_driver {
namespace dai_nodes {

namespace sensor_helpers {
class OutputRotation;

/**
 * @brief Image struct
 *
 * This struct is used to store the image, camera info, header and ffmpeg packet.
 */
class Image {
   public:
    sensor_msgs::msg::Image::UniquePtr image;
    sensor_msgs::msg::CameraInfo::UniquePtr info;
    ffmpeg_image_transport_msgs::msg::FFMPEGPacket::UniquePtr ffmpegPacket;
    sensor_msgs::msg::CompressedImage::UniquePtr compressedImg;
};
/**
 * @brief ImagePublisher class
 *
 * This class is used to publish images from the device to ROS2. It creates a publisher for the image and camera info topics.
 */
class ImagePublisher {
   public:
    /**
     * @brief Construct a new Image Publisher object
     *
     * Creates XLinkOut if synced and VideoEncoder if lowBandwidth is enabled. linkFunc is stored and returned when link is called.
     */
    ImagePublisher(std::shared_ptr<rclcpp::Node> node,
                   std::shared_ptr<dai::Pipeline> pipeline,
                   const std::string& qName,
                   dai::Node::Output* out,
                   bool synced = false,
                   bool ipcEnabled = false,
                   const utils::VideoEncoderConfig& encoderConfig = {});

    ImagePublisher(std::shared_ptr<rclcpp::Node> node,
                   std::shared_ptr<dai::Pipeline> pipeline,
                   const std::string& qName,
                   dai::Node::Output* out,
                   bool synced,
                   bool ipcEnabled,
                   const utils::VideoEncoderConfig& encoderConfig,
                   std::shared_ptr<OutputRotation> inputRotation,
                   bool sensorRotated = false);

    /// Set inputIsNV12 only when the source explicitly requests NV12 frames.
    ImagePublisher(std::shared_ptr<rclcpp::Node> node,
                   std::shared_ptr<dai::Pipeline> pipeline,
                   const std::string& qName,
                   dai::Node::Output* out,
                   bool synced,
                   bool ipcEnabled,
                   const utils::VideoEncoderConfig& encoderConfig,
                   std::shared_ptr<OutputRotation> inputRotation,
                   bool sensorRotated,
                   bool inputIsNV12);

    ~ImagePublisher();
    /**
     * @brief Setup the image publisher
     *
     * Creates Publishers, ImageConverter and CameraInfoManager. Creates a Queue and adds a callback if not synced.
     */
    void setup(std::shared_ptr<dai::Device> device, const utils::ImgConverterConfig& convConf, const utils::ImgPublisherConfig& pubConf);
    void createImageConverter(std::shared_ptr<dai::Device> device);
    void createInfoManager(std::shared_ptr<dai::Device> device);
    void addQueueCB();
    void closeQueue();
    bool isSynced();
    std::shared_ptr<dai::MessageQueue> getQueue();
    /// Link unencoded images, preserving the 3.4.0 contract even with low bandwidth enabled.
    void link(dai::Node::Input& in);
    /// Explicit spelling of link(), for consumers that process image pixels.
    void linkImage(dai::Node::Input& in);
    /// Link encoded packets when an encoder is configured, otherwise unencoded images.
    void linkEncoded(dai::Node::Input& in);
    std::string getQueueName();
    void publish(const std::shared_ptr<dai::ADatatype>& data);
    void publish(std::shared_ptr<Image> img);
    void publish(std::shared_ptr<Image> img, rclcpp::Time timestamp);
    std::shared_ptr<Image> convertData(const std::shared_ptr<dai::ADatatype>& data);
    std::shared_ptr<dai::node::VideoEncoder> createEncoder(std::shared_ptr<dai::Pipeline> pipeline, const utils::VideoEncoderConfig& encoderConfig);

   private:
    std::shared_ptr<rclcpp::Node> node;
    utils::VideoEncoderConfig encConfig;
    utils::ImgPublisherConfig pubConfig;
    utils::ImgConverterConfig convConfig;
    std::shared_ptr<camera_info_manager::CameraInfoManager> infoManager;
    std::shared_ptr<depthai_bridge::ImageConverter> converter;
    std::shared_ptr<dai::node::XLinkOut> xout;
    std::shared_ptr<dai::node::VideoEncoder> encoder;
    dai::Node::Output* out;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr infoPub;
    rclcpp::Publisher<ffmpeg_image_transport_msgs::msg::FFMPEGPacket>::SharedPtr ffmpegPub;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressedImgPub;
    image_transport::CameraPublisher imgPubIT;
    std::shared_ptr<dai::MessageQueue> dataQ;
    int cbID;
    std::string qName;
    bool ipcEnabled;
    bool synced;
};
}  // namespace sensor_helpers
}  // namespace dai_nodes
}  // namespace depthai_ros_driver
