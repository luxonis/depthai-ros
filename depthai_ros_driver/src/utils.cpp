#include "depthai_ros_driver/utils.hpp"

#include <stdexcept>

#include "depthai/pipeline/Pipeline.hpp"
namespace depthai_ros_driver {
namespace utils {
std::string getUpperCaseStr(const std::string& string) {
    std::string upper = string;
    for(auto& c : upper) c = toupper(c);
    return upper;
}

dai::PipelineAutoCalibrationMode parsePipelineAutoCalibrationMode(const std::string& mode) {
    const auto normalizedMode = getUpperCaseStr(mode);
    if(normalizedMode == "OFF") {
        return dai::PipelineAutoCalibrationMode::OFF;
    }
    if(normalizedMode == "ON_START") {
        return dai::PipelineAutoCalibrationMode::ON_START;
    }
    if(normalizedMode == "CONTINUOUS") {
        return dai::PipelineAutoCalibrationMode::CONTINUOUS;
    }
    throw std::invalid_argument("Invalid pipeline auto calibration mode '" + mode + "'. Valid values are OFF, ON_START, CONTINUOUS, or empty.");
}

dai::ImgFrame::Type parseImageType(const std::string& type) {
    const auto normalized = getUpperCaseStr(type);
    if(normalized == "NV12") return dai::ImgFrame::Type::NV12;
    if(normalized == "BGR888I" || normalized == "BGR8") return dai::ImgFrame::Type::BGR888i;
    if(normalized == "RGB888I" || normalized == "RGB8") return dai::ImgFrame::Type::RGB888i;
    if(normalized == "GRAY8" || normalized == "MONO8") return dai::ImgFrame::Type::GRAY8;
    throw std::invalid_argument("Invalid image type '" + type + "'. Valid values are NV12, BGR888i/BGR8, RGB888i/RGB8, GRAY8/MONO8.");
}

dai::TrackerType parseTrackerType(const std::string& type) {
    const auto normalized = getUpperCaseStr(type);
    if(normalized == "SHORT_TERM_IMAGELESS") return dai::TrackerType::SHORT_TERM_IMAGELESS;
    if(normalized == "SHORT_TERM_KCF") return dai::TrackerType::SHORT_TERM_KCF;
    if(normalized == "ZERO_TERM_IMAGELESS") return dai::TrackerType::ZERO_TERM_IMAGELESS;
    if(normalized == "ZERO_TERM_COLOR_HISTOGRAM") return dai::TrackerType::ZERO_TERM_COLOR_HISTOGRAM;
    throw std::invalid_argument("Invalid tracker type '" + type
                                + "'. Valid values are SHORT_TERM_IMAGELESS, SHORT_TERM_KCF, ZERO_TERM_IMAGELESS, ZERO_TERM_COLOR_HISTOGRAM.");
}

dai::TrackerIdAssignmentPolicy parseTrackerIdAssignmentPolicy(const std::string& policy) {
    const auto normalized = getUpperCaseStr(policy);
    if(normalized == "UNIQUE_ID") return dai::TrackerIdAssignmentPolicy::UNIQUE_ID;
    if(normalized == "SMALLEST_ID") return dai::TrackerIdAssignmentPolicy::SMALLEST_ID;
    throw std::invalid_argument("Invalid tracker ID assignment policy '" + policy + "'. Valid values are UNIQUE_ID, SMALLEST_ID.");
}

dai::AprilTagConfig::Family parseAprilTagFamily(const std::string& family) {
    const auto normalized = getUpperCaseStr(family);
    if(normalized == "TAG_36H11") return dai::AprilTagConfig::Family::TAG_36H11;
    if(normalized == "TAG_25H9") return dai::AprilTagConfig::Family::TAG_25H9;
    if(normalized == "TAG_16H5") return dai::AprilTagConfig::Family::TAG_16H5;
    if(normalized == "TAG_CIR21H7") return dai::AprilTagConfig::Family::TAG_CIR21H7;
    if(normalized == "TAG_STAND41H12") return dai::AprilTagConfig::Family::TAG_STAND41H12;
    throw std::invalid_argument("Invalid AprilTag family '" + family + "'. Valid values are TAG_36H11, TAG_25H9, TAG_16H5, TAG_CIR21H7, TAG_STAND41H12.");
}

dai::node::Depth::Algorithm parseDepthAlgorithm(const std::string& mode) {
    const auto normalized = getUpperCaseStr(mode);
    if(normalized == "AUTO") return dai::node::Depth::Algorithm::AUTO;
    if(normalized == "STEREO") return dai::node::Depth::Algorithm::STEREO;
    if(normalized == "NEURAL") return dai::node::Depth::Algorithm::NEURAL;
    if(normalized == "NEURAL_ASSISTED_STEREO") return dai::node::Depth::Algorithm::NEURAL_ASSISTED_STEREO;
    if(normalized == "TOF") return dai::node::Depth::Algorithm::TOF;
    if(normalized == "GPU_STEREO") return dai::node::Depth::Algorithm::GPU_STEREO;
    if(normalized == "TOF_STEREO_FUSION") return dai::node::Depth::Algorithm::TOF_STEREO_FUSION;
    throw std::invalid_argument("Invalid depth mode '" + mode
                                + "'. Valid values are AUTO, STEREO, NEURAL, NEURAL_ASSISTED_STEREO, TOF, GPU_STEREO, TOF_STEREO_FUSION.");
}

rclcpp::QoS makeQos(size_t depth, const std::string& reliability) {
    const auto normalized = getUpperCaseStr(reliability);
    if(normalized == "SENSOR_DATA") {
        return rclcpp::SensorDataQoS(rclcpp::KeepLast{depth});
    }
    rclcpp::QoS qos{rclcpp::KeepLast{depth}};
    if(normalized == "RELIABLE") {
        qos.reliable();
    } else if(normalized == "BEST_EFFORT") {
        qos.best_effort();
    } else {
        throw std::invalid_argument("Invalid QoS reliability '" + reliability + "'. Valid values are RELIABLE, BEST_EFFORT, SENSOR_DATA.");
    }
    return qos;
}
}  // namespace utils
}  // namespace depthai_ros_driver
