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
