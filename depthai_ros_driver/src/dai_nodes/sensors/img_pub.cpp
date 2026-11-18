#include "depthai_ros_driver/dai_nodes/sensors/img_pub.hpp"

#include <mutex>
#include <optional>
#include <rclcpp/logging.hpp>
#include <stdexcept>

#include "camera_info_manager/camera_info_manager.hpp"
#include "depthai/device/Device.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai/pipeline/node/Script.hpp"
#include "depthai/pipeline/node/VideoEncoder.hpp"
#include "depthai/properties/VideoEncoderProperties.hpp"
#include "depthai_bridge/ImageConverter.hpp"
#include "depthai_bridge/OutputRotation.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/output_rotation.hpp"
#include "depthai_ros_driver/dai_nodes/sensors/sensor_helpers.hpp"
#include "depthai_ros_driver/detail/abi_state.hpp"
#include "depthai_ros_driver/utils.hpp"
#include "ffmpeg_image_transport_msgs/msg/ffmpeg_packet.hpp"
#include "image_transport/image_transport.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

namespace depthai_ros_driver {
namespace dai_nodes {
namespace sensor_helpers {
namespace {
struct ImagePublisherState {
    std::shared_ptr<dai::node::ImageManip> encoderInput;
    std::shared_ptr<dai::node::Script> disparityInput;
    std::shared_ptr<OutputRotation> rotation;
    std::mutex rotatedInfoMutex;
    std::optional<std::pair<sensor_msgs::msg::CameraInfo, sensor_msgs::msg::CameraInfo>> rotatedInfo;
    bool inputRotated = false;
    bool sensorRotated = false;
};
}  // namespace

ImagePublisher::ImagePublisher(std::shared_ptr<rclcpp::Node> node,
                               std::shared_ptr<dai::Pipeline> pipeline,
                               const std::string& qName,
                               dai::Node::Output* out,
                               bool synced,
                               bool ipcEnabled,
                               const utils::VideoEncoderConfig& encoderConfig)
    : ImagePublisher(node, pipeline, qName, out, synced, ipcEnabled, encoderConfig, nullptr, false) {}

ImagePublisher::ImagePublisher(std::shared_ptr<rclcpp::Node> node,
                               std::shared_ptr<dai::Pipeline> pipeline,
                               const std::string& qName,
                               dai::Node::Output* out,
                               bool synced,
                               bool ipcEnabled,
                               const utils::VideoEncoderConfig& encoderConfig,
                               std::shared_ptr<OutputRotation> inputRotation,
                               bool sensorRotated)
    : ImagePublisher(node, pipeline, qName, out, synced, ipcEnabled, encoderConfig, inputRotation, sensorRotated, false) {}

ImagePublisher::ImagePublisher(std::shared_ptr<rclcpp::Node> node,
                               std::shared_ptr<dai::Pipeline> pipeline,
                               const std::string& qName,
                               dai::Node::Output* out,
                               bool synced,
                               bool ipcEnabled,
                               const utils::VideoEncoderConfig& encoderConfig,
                               std::shared_ptr<OutputRotation> inputRotation,
                               bool sensorRotated,
                               bool inputIsNV12) try
    : node(node), encConfig(encoderConfig), out(out), qName(qName), ipcEnabled(ipcEnabled), synced(synced) {
    auto state = detail::abiState<ImagePublisherState>(this);
    state->rotation = inputRotation;
    state->inputRotated = bool(inputRotation);
    state->sensorRotated = sensorRotated;
    const int degrees = node->get_parameter_or<int>("driver.i_output_rotation_deg", 0);
    if(degrees && !state->inputRotated && !state->sensorRotated) {
        state->rotation = std::make_shared<OutputRotation>(pipeline, *out, degrees);
        // A slow publication branch must not exhaust the native camera/depth pool.
        state->rotation->input().setBlocking(false);
        state->rotation->input().setMaxSize(1);
        this->out = &state->rotation->out();
    }
    if(encoderConfig.enabled) {
        encoder = createEncoder(pipeline, encoderConfig);
        if(pipeline->getDefaultDevice()->getPlatform() == dai::Platform::RVC4 && (!inputIsNV12 || state->rotation)) {
            // RVC4's encoder accepts NV12 only, including for MJPEG. Rectified
            // images and disparity need conversion; keep it on the
            // encoding branch so raw consumers retain their original format.
            // Already-NV12 camera output bypasses this buffer, since full-resolution
            // requests do not use the configured publisher width and height.
            state->encoderInput = pipeline->create<dai::node::ImageManip>();
            state->encoderInput->setRunOnHost(false);
            state->encoderInput->initialConfig->setFrameType(dai::ImgFrame::Type::NV12);
            this->out->link(state->encoderInput->inputImage);
            state->encoderInput->out.link(encoder->input);
        } else {
            this->out->link(encoder->input);
        }
    }
} catch(...) {
    detail::eraseAbiState(this);
    throw;
}
void ImagePublisher::setup(std::shared_ptr<dai::Device> device, const utils::ImgConverterConfig& convConf, const utils::ImgPublisherConfig& pubConf) {
    auto state = detail::abiState<ImagePublisherState>(this);
    convConfig = convConf;
    pubConfig = pubConf;
    if(state->encoderInput) state->encoderInput->setMaxOutputFrameSize(pubConfig.width * pubConfig.height * 3);
    if(state->encoderInput && convConfig.isStereo && !state->disparityInput) {
        // RVC4 StereoDepth emits Q6 RAW16 disparity even with subpixel disabled.
        // ImageManip cannot convert RAW16 to NV12. Normalize only the encoding
        // branch; raw consumers must retain the native disparity and metadata.
        state->disparityInput = state->encoderInput->getParentPipeline().create<dai::node::Script>();
        state->disparityInput->inputs["in"].setBlocking(false);
        state->disparityInput->inputs["in"].setMaxSize(1);
        state->disparityInput->setScript(R"(
# Saturate any disparity above the 8-bit transport range.
clamp = bytes(0 if high < 64 else 255 for high in range(256))
while True:
    frame = node.io['in'].get()
    if frame.getType() != ImgFrame.Type.RAW16:
        node.io['out'].send(frame)
        continue
    width, height = frame.getWidth(), frame.getHeight()
    stride = frame.getStride()
    source = bytes(frame.getData())[:stride * height]
    # Shift all little-endian words in native code, then take each low byte.
    # Bits crossing a word boundary land in the discarded high byte. This
    # avoids a Python loop over every pixel on the device.
    shifted = (int.from_bytes(source, 'little') >> 6).to_bytes(len(source), 'little')[::2]
    overflow = source[1::2].translate(clamp)
    data = (int.from_bytes(shifted, 'little') | int.from_bytes(overflow, 'little')).to_bytes(len(shifted), 'little')
    if stride != width * 2:
        data = b''.join(data[y * (stride // 2):y * (stride // 2) + width] for y in range(height))
    result = ImgFrame(width * height)
    result.setMetadata(frame)
    result.setWidth(width)
    result.setHeight(height)
    result.setStride(width)
    result.setType(ImgFrame.Type.GRAY8)
    result.setData(data)
    node.io['out'].send(result)
)");
        out->unlink(state->encoderInput->inputImage);
        out->link(state->disparityInput->inputs["in"]);
        state->disparityInput->outputs["out"].link(state->encoderInput->inputImage);
    }
    if(state->rotation) {
        const int encoderHeightMultiple =
            encoder && device->getPlatform() == dai::Platform::RVC2 ? (encConfig.profile == dai::VideoEncoderProperties::Profile::MJPEG ? 2 : 8) : 0;
        if(!state->inputRotated) state->rotation->configure(pubConfig.width, pubConfig.height, encoderHeightMultiple);
        convConfig.tfPrefix = state->rotation->rotation.frame(convConfig.tfPrefix);
    }
    if(state->sensorRotated) convConfig.tfPrefix = depthai_bridge::OutputRotation(180).frame(convConfig.tfPrefix);
    createImageConverter(device);
    createInfoManager(device);
    if(pubConfig.topicName.empty()) {
        throw std::runtime_error("Topic name cannot be empty!");
    }
    rclcpp::PublisherOptions pubOptions;
    pubOptions.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
    if(pubConfig.publishCompressed) {
        if(encConfig.profile == dai::VideoEncoderProperties::Profile::MJPEG) {
            compressedImgPub =
                node->create_publisher<sensor_msgs::msg::CompressedImage>(pubConfig.topicName + pubConfig.compressedTopicSuffix, rclcpp::QoS(10), pubOptions);
        } else {
            ffmpegPub = node->create_publisher<ffmpeg_image_transport_msgs::msg::FFMPEGPacket>(
                pubConfig.topicName + pubConfig.compressedTopicSuffix, rclcpp::QoS(10), pubOptions);
        }
        infoPub =
            node->create_publisher<sensor_msgs::msg::CameraInfo>(pubConfig.topicName + pubConfig.infoSuffix + "/camera_info", rclcpp::QoS(10), pubOptions);
    } else {
        imgPubIT = image_transport::create_camera_publisher(node.get(), pubConfig.topicName + pubConfig.topicSuffix);
    }
    if(!synced) {
        if(encConfig.enabled) {
            dataQ = encoder->out.createOutputQueue(pubConf.maxQSize, pubConf.qBlocking);
        } else {
            dataQ = out->createOutputQueue(pubConf.maxQSize, pubConf.qBlocking);
        }
        addQueueCB();
    }
}

void ImagePublisher::createImageConverter(std::shared_ptr<dai::Device> device) {
    converter = std::make_shared<depthai_bridge::ImageConverter>(convConfig.tfPrefix, convConfig.interleaved, convConfig.getBaseDeviceTimestamp);
    converter->setUpdateRosBaseTimeOnToRosMsg(convConfig.updateROSBaseTimeOnRosMsg);
    if(convConfig.lowBandwidth) {
        converter->convertFromBitstream(convConfig.encoding);
        if(convConfig.isStereo && !convConfig.outputDisparity) {
            try {
                auto calHandler = device->readCalibration();
                double baseline = calHandler.getBaselineDistance(pubConfig.leftSocket, pubConfig.rightSocket, false);
                if(convConfig.reverseSocketOrder) {
                    baseline = calHandler.getBaselineDistance(pubConfig.rightSocket, pubConfig.leftSocket, false);
                }
                converter->convertDispToDepth(baseline);
            } catch(const std::exception& e) {
                RCLCPP_DEBUG(node->get_logger(), "Failed to convert disparity to depth: %s", e.what());
            }
        }
    }
    if(convConfig.addExposureOffset) {
        converter->addExposureOffset(convConfig.expOffset);
    }
    if(convConfig.reverseSocketOrder) {
        converter->reverseStereoSocketOrder();
    }
    if(convConfig.alphaScalingEnabled) {
        converter->setAlphaScaling(convConfig.alphaScaling);
    }
    if(convConfig.isStereo && !convConfig.outputDisparity) {
        auto calHandler = device->readCalibration();
        double baseline = calHandler.getBaselineDistance(pubConfig.leftSocket, pubConfig.rightSocket, false);
        if(convConfig.reverseSocketOrder) {
            baseline = calHandler.getBaselineDistance(pubConfig.rightSocket, pubConfig.leftSocket, false);
        }
        converter->convertDispToDepth(baseline);
    }
    converter->setFFMPEGEncoding(convConfig.ffmpegEncoder);
}

std::shared_ptr<dai::node::VideoEncoder> ImagePublisher::createEncoder(std::shared_ptr<dai::Pipeline> pipeline,
                                                                       const utils::VideoEncoderConfig& encoderConfig) {
    auto enc = pipeline->create<dai::node::VideoEncoder>();
    enc->setQuality(encoderConfig.quality);
    enc->setProfile(encoderConfig.profile);
    if(encoderConfig.profile != dai::VideoEncoderProperties::Profile::MJPEG) {
        enc->setBitrate(encoderConfig.bitrate);
        enc->setKeyframeFrequency(encoderConfig.frameFreq);
    }
    return enc;
}
void ImagePublisher::createInfoManager(std::shared_ptr<dai::Device> device) {
    auto state = detail::abiState<ImagePublisherState>(this);
    infoManager = std::make_shared<camera_info_manager::CameraInfoManager>(
        node->create_sub_node(std::string(node->get_name()) + "/" + pubConfig.daiNodeName).get(), "/" + pubConfig.daiNodeName + pubConfig.infoMgrSuffix);
    if(pubConfig.calibrationFile.empty()) {
        auto calHandler = device->readCalibration();
        auto info = sensor_helpers::getCalibInfo(node->get_logger(), converter, calHandler, pubConfig.socket, pubConfig.width, pubConfig.height);
        if(pubConfig.rectified) {
            std::fill(info.d.begin(), info.d.end(), 0.0);
            info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        }
        infoManager->setCameraInfo(info);
    } else if(!infoManager->loadCameraInfo(pubConfig.calibrationFile)) {
        throw std::runtime_error("Failed to load camera calibration for " + pubConfig.topicName + " from " + pubConfig.calibrationFile);
    }
    if(state->rotation || state->sensorRotated) {
        auto info = infoManager->getCameraInfo();
        if(pubConfig.undistorted) std::fill(info.d.begin(), info.d.end(), 0.0);
        depthai_bridge::OutputRotation(node->get_parameter_or<int>("driver.i_output_rotation_deg", 0)).cameraInfo(info);
    }
};
ImagePublisher::~ImagePublisher() {
    closeQueue();
    detail::eraseAbiState(this);
};

void ImagePublisher::closeQueue() {
    if(dataQ && !dataQ->isClosed()) {
        dataQ->removeCallback(cbID);
        dataQ->close();
    }
}
void ImagePublisher::linkImage(dai::Node::Input& in) {
    link(in);
}
void ImagePublisher::link(dai::Node::Input& in) {
    out->link(in);
}
void ImagePublisher::linkEncoded(dai::Node::Input& in) {
    (encoder ? encoder->out : *out).link(in);
}
std::shared_ptr<dai::MessageQueue> ImagePublisher::getQueue() {
    return dataQ;
}
bool ImagePublisher::isSynced() {
    return synced;
}
void ImagePublisher::addQueueCB() {
    cbID = dataQ->addCallback([this](const std::shared_ptr<dai::ADatatype>& data) { publish(data); });
}

std::string ImagePublisher::getQueueName() {
    return qName;
}
std::shared_ptr<Image> ImagePublisher::convertData(const std::shared_ptr<dai::ADatatype>& data) {
    auto state = detail::abiState<ImagePublisherState>(this);
    sensor_msgs::msg::CameraInfo info;
    auto img = std::make_shared<Image>();
    if(encConfig.enabled) {
        auto daiImg = std::dynamic_pointer_cast<dai::EncodedFrame>(data);
        if(pubConfig.calibrationFile.empty()) {
            info = converter->generateCameraInfo(daiImg);
        } else {
            info = infoManager->getCameraInfo();
        }
        if(pubConfig.publishCompressed) {
            info.header = converter->getRosHeader(daiImg, convConfig.addExposureOffset, convConfig.expOffset);
            if(encConfig.profile == dai::VideoEncoderProperties::Profile::MJPEG) {
                std::deque<sensor_msgs::msg::CompressedImage> deq;
                converter->toRosCompressedMsg(daiImg, deq);
                img->compressedImg = std::make_unique<sensor_msgs::msg::CompressedImage>(deq.front());
            } else {
                std::deque<ffmpeg_image_transport_msgs::msg::FFMPEGPacket> deq;
                converter->toRosFFMPEGPacket(daiImg, deq);
                img->ffmpegPacket = std::make_unique<ffmpeg_image_transport_msgs::msg::FFMPEGPacket>(deq.front());
            }
        } else {
            auto rawMsg = [&]() {
                if(state->rotation && convConfig.isStereo && pubConfig.calibrationFile.empty()) {
                    auto decodeInfo = info;
                    decodeInfo.p[0] = std::abs(info.k[state->rotation->rotation.swapsAxes() ? 3 : 0]);
                    return converter->toRosMsgRawPtr(daiImg, decodeInfo);
                }
                return converter->toRosMsgRawPtr(daiImg, info);
            }();
            info.header = rawMsg.header;
            sensor_msgs::msg::Image::UniquePtr msg = std::make_unique<sensor_msgs::msg::Image>(rawMsg);
            img->image = std::move(msg);
        }
    } else {
        auto daiImg = std::dynamic_pointer_cast<dai::ImgFrame>(data);
        if(pubConfig.calibrationFile.empty()) {
            info = converter->generateCameraInfo(daiImg);
        } else {
            info = infoManager->getCameraInfo();
        }
        auto rawMsg = converter->toRosMsgRawPtr(daiImg, info);
        info.header = rawMsg.header;
        sensor_msgs::msg::Image::UniquePtr msg = std::make_unique<sensor_msgs::msg::Image>(rawMsg);
        img->image = std::move(msg);
    }
    if(pubConfig.rectified) {
        info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    }
    if(pubConfig.undistorted) {
        std::fill(info.d.begin(), info.d.end(), 0.0);
    }
    if(state->rotation || state->sensorRotated) {
        const auto header = info.header;
        info.header = std_msgs::msg::Header();
        std::lock_guard<std::mutex> lock(state->rotatedInfoMutex);
        if(!state->rotatedInfo || state->rotatedInfo->first != info) {
            auto native = info;
            if(state->sensorRotated) {
                // Sensor readout orientation does not add an ImageManip homography.
                // Rotate the per-frame calibration, retaining its crop/resize,
                // distortion model and full coefficient vector (or custom file).
                depthai_bridge::OutputRotation(180).cameraInfo(info);
            } else {
                state->rotation->cameraInfo(info, pubConfig.calibrationFile.empty());
            }
            state->rotatedInfo = std::make_pair(std::move(native), info);
        } else {
            info = state->rotatedInfo->second;
        }
        info.header = header;
        // The image converter already uses the output frame.
        info.header.frame_id = convConfig.tfPrefix;
    }
    sensor_msgs::msg::CameraInfo::UniquePtr infoMsg = std::make_unique<sensor_msgs::msg::CameraInfo>(info);
    img->info = std::move(infoMsg);
    return img;
}
void ImagePublisher::publish(std::shared_ptr<Image> img) {
    if(pubConfig.publishCompressed) {
        if(encConfig.profile == dai::VideoEncoderProperties::Profile::MJPEG) {
            compressedImgPub->publish(std::move(img->compressedImg));
        } else {
            ffmpegPub->publish(std::move(img->ffmpegPacket));
        }
        infoPub->publish(std::move(img->info));
    } else {
        if(!pubConfig.lazyPub || imgPubIT.getNumSubscribers() > 0) {
            if(ipcEnabled) {
                imgPubIT.publish(std::move(img->image), std::move(img->info));
            } else {
                imgPubIT.publish(*img->image, *img->info);
            }
        }
    }
}
void ImagePublisher::publish(std::shared_ptr<Image> img, rclcpp::Time timestamp) {
    img->info->header.stamp = timestamp;
    if(pubConfig.publishCompressed) {
        if(encConfig.profile == dai::VideoEncoderProperties::Profile::MJPEG) {
            img->compressedImg->header.stamp = timestamp;
        } else {
            img->ffmpegPacket->header.stamp = timestamp;
        }
    } else {
        img->image->header.stamp = timestamp;
    }
    publish(img);
}

void ImagePublisher::publish(const std::shared_ptr<dai::ADatatype>& data) {
    if(rclcpp::ok()) {
        auto img = convertData(data);
        publish(img);
    }
}
}  // namespace sensor_helpers
}  // namespace dai_nodes
}  // namespace depthai_ros_driver
