#pragma once

#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/CameraExposureOffset.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/AprilTagConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Depth.hpp"
#include "depthai/properties/ObjectTrackerProperties.hpp"
#include "depthai/properties/VideoEncoderProperties.hpp"
#include "rclcpp/qos.hpp"

namespace dai {
class Pipeline;
}  // namespace dai

namespace depthai_ros_driver {
namespace utils {
template <typename T>
T getValFromMap(const std::string& name, const std::unordered_map<std::string, T>& map) {
    try {
        return map.at(name);
    } catch(const std::out_of_range& e) {
        std::stringstream stream;
        stream << "Unable to find name " << name.c_str() << " in map.\n";
        stream << "Map values:\n";
        for(auto it = map.cbegin(); it != map.cend(); ++it) {
            stream << it->first << "\n";
        }
        throw std::out_of_range(stream.str());
    }
}
std::string getUpperCaseStr(const std::string& string);
dai::PipelineAutoCalibrationMode parsePipelineAutoCalibrationMode(const std::string& mode);
dai::ImgFrame::Type parseImageType(const std::string& type);
dai::TrackerType parseTrackerType(const std::string& type);
dai::TrackerIdAssignmentPolicy parseTrackerIdAssignmentPolicy(const std::string& policy);
dai::AprilTagConfig::Family parseAprilTagFamily(const std::string& family);
dai::node::Depth::Algorithm parseDepthAlgorithm(const std::string& mode);
rclcpp::QoS makeQos(size_t depth, const std::string& reliability);
struct VideoEncoderConfig {
    bool enabled = false;
    int quality = 50;
    dai::VideoEncoderProperties::Profile profile = dai::VideoEncoderProperties::Profile::MJPEG;
    int frameFreq = 30;
    int bitrate = 0;
};
struct ImgConverterConfig {
    std::string tfPrefix = "";
    bool interleaved = false;
    bool getBaseDeviceTimestamp = false;
    bool updateROSBaseTimeOnRosMsg = false;
    bool lowBandwidth = false;
    bool isStereo = false;
    dai::ImgFrame::Type encoding = dai::ImgFrame::Type::NV12;
    bool addExposureOffset = false;
    dai::CameraExposureOffset expOffset = dai::CameraExposureOffset::START;
    bool reverseSocketOrder = false;
    bool alphaScalingEnabled = false;
    double alphaScaling = 1.0;
    bool outputDisparity = false;
    std::string ffmpegEncoder = "libx264";
};

struct ImgPublisherConfig {
    std::string daiNodeName = "";
    std::string topicName = "";
    bool lazyPub = false;
    dai::CameraBoardSocket socket = dai::CameraBoardSocket::AUTO;
    dai::CameraBoardSocket leftSocket = dai::CameraBoardSocket::CAM_B;
    dai::CameraBoardSocket rightSocket = dai::CameraBoardSocket::CAM_C;
    std::string calibrationFile = "";
    std::string topicSuffix = "/image_raw";
    std::string infoSuffix = "";
    std::string compressedTopicSuffix = "/image_raw/compressed";
    std::string infoMgrSuffix = "";
    bool rectified = false;
    bool undistorted = false;
    int width = 0;
    int height = 0;
    int maxQSize = 8;
    bool qBlocking = false;
    bool publishCompressed = false;
    std::string qosReliability = "RELIABLE";
};
}  // namespace utils
}  // namespace depthai_ros_driver
