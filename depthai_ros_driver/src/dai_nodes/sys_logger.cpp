#include "depthai_ros_driver/dai_nodes/sys_logger.hpp"

#include <type_traits>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/SystemInformation.hpp"
#include "depthai/pipeline/datatype/SystemInformationRVC4.hpp"
#include "depthai/pipeline/node/SystemLogger.hpp"
#include "rclcpp/node.hpp"

namespace depthai_ros_driver {
namespace dai_nodes {
SysLogger::SysLogger(
    const std::string& daiNodeName, std::shared_ptr<rclcpp::Node> node, std::shared_ptr<dai::Pipeline> pipeline, std::string deviceName, bool rsCompat)
    : BaseNode(daiNodeName, node, pipeline, deviceName, rsCompat) {
    RCLCPP_DEBUG(node->get_logger(), "Creating node %s", daiNodeName.c_str());
    setNames();
    sysNode = pipeline->create<dai::node::SystemLogger>();
    setInOut(pipeline);
    RCLCPP_DEBUG(node->get_logger(), "Node %s created", daiNodeName.c_str());
}
SysLogger::~SysLogger() = default;

void SysLogger::setNames() {
    loggerQName = getName() + "_queue";
}

void SysLogger::setInOut(std::shared_ptr<dai::Pipeline> /* pipeline */) {}

void SysLogger::setupQueues(std::shared_ptr<dai::Device> device) {
    loggerQ = sysNode->out.createOutputQueue(8, false);
    updater = std::make_shared<diagnostic_updater::Updater>(getROSNode());
    updater->setHardwareID(getROSNode()->get_fully_qualified_name() + std::string("_") + device->getDeviceId() + std::string("_") + device->getDeviceName());
    updater->add("sys_logger", std::bind(&SysLogger::produceDiagnostics, this, std::placeholders::_1));
}

void SysLogger::closeQueues() {
    loggerQ->close();
}

std::string SysLogger::sysInfoToString(const dai::SystemInformation& sysInfo) {
    std::stringstream ss;
    ss << "System Information: " << std::endl;
    ss << "  Leon CSS CPU Usage: " << sysInfo.leonCssCpuUsage.average * 100 << std::endl;
    ss << "  Leon MSS CPU Usage: " << sysInfo.leonMssCpuUsage.average * 100 << std::endl;
    ss << " Ddr Memory Usage: " << sysInfo.ddrMemoryUsage.used / (1024.0f * 1024.0f) << std::endl;
    ss << " Ddr Memory Total: " << sysInfo.ddrMemoryUsage.total / (1024.0f * 1024.0f) << std::endl;
    ss << " Cmx Memory Usage: " << sysInfo.cmxMemoryUsage.used / (1024.0f * 1024.0f) << std::endl;
    ss << " Cmx Memory Total: " << sysInfo.cmxMemoryUsage.total << std::endl;
    ss << " Leon CSS Memory Usage: " << sysInfo.leonCssMemoryUsage.used / (1024.0f * 1024.0f) << std::endl;
    ss << " Leon CSS Memory Total: " << sysInfo.leonCssMemoryUsage.total / (1024.0f * 1024.0f) << std::endl;
    ss << " Leon MSS Memory Usage: " << sysInfo.leonMssMemoryUsage.used / (1024.0f * 1024.0f) << std::endl;
    ss << " Leon MSS Memory Total: " << sysInfo.leonMssMemoryUsage.total / (1024.0f * 1024.0f) << std::endl;
    ss << " Average Chip Temperature: " << sysInfo.chipTemperature.average << std::endl;
    ss << " Leon CSS Chip Temperature: " << sysInfo.chipTemperature.css << std::endl;
    ss << " Leon MSS Chip Temperature: " << sysInfo.chipTemperature.mss << std::endl;
    ss << " UPA Chip Temperature: " << sysInfo.chipTemperature.upa << std::endl;
    ss << " DSS Chip Temperature: " << sysInfo.chipTemperature.dss << std::endl;

    return ss.str();
}

void SysLogger::populateDiagnostics(const dai::SystemInformation& sysInfo, diagnostic_updater::DiagnosticStatusWrapper& stat) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "System Information");
    stat.add("Leon CSS CPU Usage", sysInfo.leonCssCpuUsage.average * 100);
    stat.add("Leon MSS CPU Usage", sysInfo.leonMssCpuUsage.average * 100);
    stat.add("Ddr Memory Usage", sysInfo.ddrMemoryUsage.used / (1024.0f * 1024.0f));
    stat.add("Ddr Memory Total", sysInfo.ddrMemoryUsage.total / (1024.0f * 1024.0f));
    stat.add("Cmx Memory Usage", sysInfo.cmxMemoryUsage.used / (1024.0f * 1024.0f));
    stat.add("Cmx Memory Total", sysInfo.cmxMemoryUsage.total);
    stat.add("Leon CSS Memory Usage", sysInfo.leonCssMemoryUsage.used / (1024.0f * 1024.0f));
    stat.add("Leon CSS Memory Total", sysInfo.leonCssMemoryUsage.total / (1024.0f * 1024.0f));
    stat.add("Leon MSS Memory Usage", sysInfo.leonMssMemoryUsage.used / (1024.0f * 1024.0f));
    stat.add("Leon MSS Memory Total", sysInfo.leonMssMemoryUsage.total / (1024.0f * 1024.0f));
    stat.add("Average Chip Temperature", sysInfo.chipTemperature.average);
    stat.add("Leon CSS Chip Temperature", sysInfo.chipTemperature.css);
    stat.add("Leon MSS Chip Temperature", sysInfo.chipTemperature.mss);
    stat.add("UPA Chip Temperature", sysInfo.chipTemperature.upa);
    stat.add("DSS Chip Temperature", sysInfo.chipTemperature.dss);
}

namespace {
template <typename T, typename = void>
struct HasRvc4Telemetry : std::false_type {};

template <typename T>
struct HasRvc4Telemetry<T,
                        std::void_t<decltype(std::declval<const T&>().gpuUtilizationPercent),
                                    decltype(std::declval<const T&>().dspHvxActivityPercent),
                                    decltype(std::declval<const T&>().dspHmxActivityPercent),
                                    decltype(std::declval<const T&>().dspQ6LoadKcps),
                                    decltype(std::declval<const T&>().powerSystemWatts),
                                    decltype(std::declval<const T&>().powerProcessorWatts),
                                    decltype(std::declval<const T&>().powerPoeWatts),
                                    decltype(std::declval<const T&>().powerTofWatts)>> : std::true_type {};

template <typename T>
void addOptionalRvc4Telemetry(const T& sysInfo, diagnostic_updater::DiagnosticStatusWrapper& stat) {
    if constexpr(HasRvc4Telemetry<T>::value) {
        if(sysInfo.gpuUtilizationPercent >= 0.0) stat.add("GPU Utilization (%)", sysInfo.gpuUtilizationPercent);
        if(sysInfo.dspHvxActivityPercent >= 0.0) stat.add("DSP HVX Activity (%)", sysInfo.dspHvxActivityPercent);
        if(sysInfo.dspHmxActivityPercent >= 0.0) stat.add("DSP HMX Activity (%)", sysInfo.dspHmxActivityPercent);
        if(sysInfo.dspQ6LoadKcps >= 0.0) stat.add("DSP Q6 Load (kCPS)", sysInfo.dspQ6LoadKcps);
        if(sysInfo.powerSystemWatts >= 0.0) stat.add("System Power (W)", sysInfo.powerSystemWatts);
        if(sysInfo.powerProcessorWatts >= 0.0) stat.add("Processor Power (W)", sysInfo.powerProcessorWatts);
        if(sysInfo.powerPoeWatts >= 0.0) stat.add("PoE Power (W)", sysInfo.powerPoeWatts);
        if(sysInfo.powerTofWatts >= 0.0) stat.add("ToF Power (W)", sysInfo.powerTofWatts);
    } else {
        (void)sysInfo;
        (void)stat;
    }
}
}  // namespace

void SysLogger::populateDiagnostics(const dai::SystemInformationRVC4& sysInfo, diagnostic_updater::DiagnosticStatusWrapper& stat) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "System Information");
    stat.add("CPU Usage", sysInfo.cpuAvgUsage.average * 100.0f);
    stat.add("Process CPU Usage", sysInfo.processCpuAvgUsage.average * 100.0f);
    stat.add("Ddr Memory Usage", sysInfo.ddrMemoryUsage.used / (1024.0f * 1024.0f));
    stat.add("Ddr Memory Total", sysInfo.ddrMemoryUsage.total / (1024.0f * 1024.0f));
    stat.add("Process Memory Usage", sysInfo.processMemoryUsage / (1024.0 * 1024.0));
    stat.add("Average Chip Temperature", sysInfo.chipTemperature.average);
    stat.add("CPU Chip Temperature", sysInfo.chipTemperature.cpuss);
    stat.add("GPU Chip Temperature", sysInfo.chipTemperature.gpuss);
    stat.add("Modem Chip Temperature", sysInfo.chipTemperature.mdmss);
    stat.add("Video Chip Temperature", sysInfo.chipTemperature.video);
    stat.add("DDR Chip Temperature", sysInfo.chipTemperature.ddr);
    stat.add("Camera Chip Temperature", sysInfo.chipTemperature.camera);
    addOptionalRvc4Telemetry(sysInfo, stat);
}

void SysLogger::produceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat) {
    try {
        bool timeout = false;
        auto rawData = loggerQ->get<dai::ADatatype>(std::chrono::seconds(5), timeout);
        if(timeout || !rawData) {
            stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "No Data");
            return;
        }
        if(auto sysInfo = std::dynamic_pointer_cast<dai::SystemInformation>(rawData)) {
            populateDiagnostics(*sysInfo, stat);
        } else if(auto sysInfoRvc4 = std::dynamic_pointer_cast<dai::SystemInformationRVC4>(rawData)) {
            populateDiagnostics(*sysInfoRvc4, stat);
        } else {
            stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Unsupported SystemInformation message type");
        }
    } catch(const std::exception& e) {
        RCLCPP_ERROR(getROSNode()->get_logger(), "No data on logger queue!");
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, e.what());
    }
}

}  // namespace dai_nodes
}  // namespace depthai_ros_driver
