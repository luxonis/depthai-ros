#include <gtest/gtest.h>

#include <map>
#include <string>
#include <type_traits>

#include "depthai/pipeline/datatype/SystemInformation.hpp"
#include "depthai/pipeline/datatype/SystemInformationRVC4.hpp"
#include "depthai_ros_driver/dai_nodes/sys_logger.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_status_wrapper.hpp"

namespace {

template <typename T, typename = void>
struct HasRvc4Telemetry : std::false_type {};

template <typename T>
struct HasRvc4Telemetry<T, std::void_t<decltype(std::declval<T&>().gpuUtilizationPercent), decltype(std::declval<T&>().powerSystemWatts)>> : std::true_type {};

template <typename T>
void setOptionalRvc4Telemetry(T& info) {
    if constexpr(HasRvc4Telemetry<T>::value) {
        info.gpuUtilizationPercent = 32.5;
        info.powerSystemWatts = 6.4;
    } else {
        (void)info;
    }
}

std::map<std::string, std::string> valuesToMap(const diagnostic_updater::DiagnosticStatusWrapper& stat) {
    std::map<std::string, std::string> values;
    for(const auto& kv : stat.values) {
        values[kv.key] = kv.value;
    }
    return values;
}

}  // namespace

TEST(SysLoggerDiagnostics, PopulatesRvc2Metrics) {
    dai::SystemInformation info;
    info.leonCssCpuUsage.average = 0.25f;
    info.leonMssCpuUsage.average = 0.50f;
    info.ddrMemoryUsage.used = 64 * 1024 * 1024;
    info.ddrMemoryUsage.total = 512 * 1024 * 1024;
    info.chipTemperature.average = 42.5f;

    diagnostic_updater::DiagnosticStatusWrapper stat;
    depthai_ros_driver::dai_nodes::SysLogger::populateDiagnostics(info, stat);

    EXPECT_EQ(stat.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
    const auto kv = valuesToMap(stat);
    EXPECT_TRUE(kv.count("Leon CSS CPU Usage"));
    EXPECT_TRUE(kv.count("Leon MSS CPU Usage"));
    EXPECT_TRUE(kv.count("Ddr Memory Usage"));
    EXPECT_TRUE(kv.count("Average Chip Temperature"));
}

TEST(SysLoggerDiagnostics, PopulatesRvc4Metrics) {
    dai::SystemInformationRVC4 info;
    info.cpuAvgUsage.average = 0.40f;
    info.processCpuAvgUsage.average = 0.15f;
    info.ddrMemoryUsage.used = 256 * 1024 * 1024;
    info.ddrMemoryUsage.total = 4096LL * 1024 * 1024;
    info.processMemoryUsage = 128 * 1024 * 1024;
    info.chipTemperature.average = 48.0f;
    info.chipTemperature.cpuss = 50.0f;
    info.chipTemperature.gpuss = 47.0f;
    setOptionalRvc4Telemetry(info);

    diagnostic_updater::DiagnosticStatusWrapper stat;
    depthai_ros_driver::dai_nodes::SysLogger::populateDiagnostics(info, stat);

    EXPECT_EQ(stat.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
    const auto kv = valuesToMap(stat);
    EXPECT_TRUE(kv.count("CPU Usage"));
    EXPECT_TRUE(kv.count("Process CPU Usage"));
    EXPECT_TRUE(kv.count("Ddr Memory Usage"));
    EXPECT_TRUE(kv.count("Process Memory Usage"));
    EXPECT_TRUE(kv.count("Average Chip Temperature"));
    EXPECT_TRUE(kv.count("CPU Chip Temperature"));
    EXPECT_TRUE(kv.count("GPU Chip Temperature"));
    if constexpr(HasRvc4Telemetry<dai::SystemInformationRVC4>::value) {
        EXPECT_TRUE(kv.count("GPU Utilization (%)"));
        EXPECT_TRUE(kv.count("System Power (W)"));
        EXPECT_FALSE(kv.count("DSP HVX Activity (%)"));
        EXPECT_FALSE(kv.count("PoE Power (W)"));
    }
}
