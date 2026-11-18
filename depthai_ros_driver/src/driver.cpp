#include "depthai_ros_driver/driver.hpp"

#include <cstdlib>
#include <fstream>
#include <stdexcept>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai_bridge/OutputRotation.hpp"
#include "depthai_bridge/TFPublisher.hpp"
#include "depthai_bridge/depthaiUtility.hpp"
#include "depthai_ros_driver/detail/abi_state.hpp"
#include "depthai_ros_driver/pipeline/pipeline_generator.hpp"
#include "depthai_ros_driver/utils.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/version.h"
#include "tf2_ros/static_transform_broadcaster.h"

namespace depthai_ros_driver {
namespace {
struct DriverState {
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> rotationTfPub;
};
}  // namespace

Driver::Driver(const rclcpp::NodeOptions& options) : rclcpp::Node("driver", options) {
    //  Since we cannot use shared_from this before the object is initialized, we need to use a timer to start the device.
    // to prevent starting multiple times when not using static executor
    if(!starting) {
        startTimer = this->create_wall_timer(std::chrono::seconds(1), [this]() {
            starting = true;
            // A component may be unloaded before its ROS context shuts down.
            // Register after shared ownership exists and never retain a raw
            // pointer (or keep the component alive through its own context).
            std::weak_ptr<Driver> weakSelf = std::static_pointer_cast<Driver>(shared_from_this());
            rclcpp::on_shutdown([weakSelf]() {
                if(auto driver = weakSelf.lock()) driver->stop();
            }, get_node_base_interface()->get_context());
            start();
            srvGroup = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

            paramCBHandle = this->add_on_set_parameters_callback(std::bind(&Driver::parameterCB, this, std::placeholders::_1));
#if RCLCPP_VERSION_MAJOR >= 28
            startSrv = this->create_service<Trigger>(
                "~/start_driver", std::bind(&Driver::startCB, this, std::placeholders::_1, std::placeholders::_2), rclcpp::ServicesQoS(), srvGroup);
            stopSrv = this->create_service<Trigger>(
                "~/stop_driver", std::bind(&Driver::stopCB, this, std::placeholders::_1, std::placeholders::_2), rclcpp::ServicesQoS(), srvGroup);
            savePipelineSrv = this->create_service<Trigger>(
                "~/save_pipeline", std::bind(&Driver::savePipelineCB, this, std::placeholders::_1, std::placeholders::_2), rclcpp::ServicesQoS(), srvGroup);
            saveCalibSrv = this->create_service<Trigger>(
                "~/save_calibration", std::bind(&Driver::saveCalibCB, this, std::placeholders::_1, std::placeholders::_2), rclcpp::ServicesQoS(), srvGroup);
#else
            startSrv = this->create_service<Trigger>("~/start_driver",
                                                     std::bind(&Driver::startCB, this, std::placeholders::_1, std::placeholders::_2),
                                                     rclcpp::ServicesQoS().get_rmw_qos_profile(),
                                                     srvGroup);
            stopSrv = this->create_service<Trigger>("~/stop_driver",
                                                    std::bind(&Driver::stopCB, this, std::placeholders::_1, std::placeholders::_2),
                                                    rclcpp::ServicesQoS().get_rmw_qos_profile(),
                                                    srvGroup);
            savePipelineSrv = this->create_service<Trigger>("~/save_pipeline",
                                                            std::bind(&Driver::savePipelineCB, this, std::placeholders::_1, std::placeholders::_2),
                                                            rclcpp::ServicesQoS().get_rmw_qos_profile(),
                                                            srvGroup);
            saveCalibSrv = this->create_service<Trigger>("~/save_calibration",
                                                         std::bind(&Driver::saveCalibCB, this, std::placeholders::_1, std::placeholders::_2),
                                                         rclcpp::ServicesQoS().get_rmw_qos_profile(),
                                                         srvGroup);
#endif

            diagSub =
                this->create_subscription<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10, std::bind(&Driver::diagCB, this, std::placeholders::_1));
            RCLCPP_INFO(get_logger(), "Driver ready!");
            startTimer->cancel();
        });
    }
}
void Driver::onConfigure() {
    ph = std::make_unique<param_handlers::DriverParamHandler>(shared_from_this(), "driver");
    ph->declareParams();
    getDeviceType();
    createPipeline();
    setupQueues();
    setIR();
    // If model name not set get one from the device
    std::string camModel = ph->getParam<std::string>("i_tf_device_model");
    if(camModel.empty()) {
        camModel = device->getDeviceName();
    }

    if(ph->getParam<bool>("i_publish_tf_from_calibration")) {
        const auto imuSensor = ph->getParam<std::string>("i_tf_imu_sensor");
        auto detectedImu = ph->getParam<std::string>("i_tf_imu_from_descr") == "true" && imuSensor.empty() ? device->getConnectedIMU() : "";
        if(detectedImu == "NONE") detectedImu = "";
        tfPub = std::make_unique<depthai_bridge::TFPublisher>(shared_from_this(),
                                                              device->readCalibration(),
                                                              device->getConnectedCameraFeatures(),
                                                              ph->getParam<std::string>("i_tf_device_name"),
                                                              camModel,
                                                              ph->getParam<std::string>("i_tf_base_frame"),
                                                              ph->getParam<std::string>("i_tf_parent_frame"),
                                                              ph->getParam<std::string>("i_tf_cam_pos_x"),
                                                              ph->getParam<std::string>("i_tf_cam_pos_y"),
                                                              ph->getParam<std::string>("i_tf_cam_pos_z"),
                                                              ph->getParam<std::string>("i_tf_cam_roll"),
                                                              ph->getParam<std::string>("i_tf_cam_pitch"),
                                                              ph->getParam<std::string>("i_tf_cam_yaw"),
                                                              ph->getParam<std::string>("i_tf_imu_from_descr"),
                                                              ph->getParam<std::string>("i_tf_custom_urdf_location"),
                                                              ph->getParam<std::string>("i_tf_custom_xacro_args"),
                                                              ph->getParam<bool>("i_rs_compat"),
                                                              ph->getParam<std::string>("i_tf_prefix"),
                                                              detectedImu,
                                                              imuSensor,
                                                              ph->getParam<std::string>("i_tf_imu_frame"),
                                                              ph->getParam<std::string>("i_tf_pose_source"),
                                                              ph->getParam<std::string>("i_tf_model_selection"),
                                                              ph->getParam<std::string>("i_tf_fallback_model"),
                                                              ph->getParam<std::string>("i_tf_mesh_model"),
                                                              ph->getParam<std::string>("i_tf_legacy_frame_aliases"));
    }
    depthai_bridge::OutputRotation rotation(ph->getParam<int>("i_output_rotation_deg"));
    if(rotation.enabled()) {
        auto state = detail::abiState<DriverState>(this);
        state->rotationTfPub = std::make_unique<tf2_ros::StaticTransformBroadcaster>(shared_from_this());
        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        auto prefix = depthai_bridge::resolveFramePrefix(ph->getParam<std::string>("i_tf_prefix"), get_name());
        for(const auto& camera : device->getConnectedCameraFeatures()) {
            auto socket = depthai_bridge::getSocketName(camera.socket, device->getDeviceName(), ph->getParam<bool>("i_rs_compat"));
            auto tf = rotation.transform(depthai_bridge::getOpticalFrameName(prefix, socket, ph->getParam<bool>("i_rs_compat")));
            tf.header.stamp = now();
            transforms.push_back(tf);
        }
        state->rotationTfPub->sendTransform(transforms);
    }
    pipeline->start();
    const auto* rosDistro = std::getenv("ROS_DISTRO");
    RCLCPP_WARN(get_logger(),
                "If you detect any issues with %s release, please report "
                "issues to GH: https://github.com/luxonis/depthai-ros/issues/719",
                rosDistro != nullptr ? rosDistro : "the current ROS");
}

void Driver::diagCB(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
    for(const auto& status : msg->status) {
        if(status.name == get_name() + std::string(": sys_logger")) {
            if(status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR) {
                RCLCPP_ERROR(get_logger(), "Driver diagnostics error: %s", status.message.c_str());
                if(ph->getParam<bool>("i_restart_on_diagnostics_error")) {
                    restart();
                };
            }
        }
    }
}

void Driver::start() {
    RCLCPP_INFO(this->get_logger(), "Starting driver.");
    if(!camRunning) {
        onConfigure();
    } else {
        RCLCPP_INFO(this->get_logger(), "Driver already running!.");
    }
}

void Driver::stop() {
    if(rclcpp::ok()) {
        RCLCPP_INFO(get_logger(), "Stopping driver.");
    }
    if(camRunning) {
        pipeline->stop();
        // stop() closes queues but does not join host-node callback threads.
        // Their ROS callback owners must remain alive until wait() completes.
        pipeline->wait();
        generator.reset();
        camRunning = false;
        if(rclcpp::ok()) {
            RCLCPP_INFO(get_logger(), "Driver stopped!");
        }
    } else {
        if(rclcpp::ok()) {
            RCLCPP_INFO(get_logger(), "Driver already stopped!");
        }
    }
    detail::eraseAbiState(this);
    if(!rclcpp::ok(get_node_base_interface()->get_context())) {
        // Dynamic-calibration workers live until their nodes are destroyed. Release
        // them before process-wide OpenCV state is torn down. Keep the stopped
        // pipeline available to services while the ROS context is still alive.
        pipeline.reset();
        tfPub.reset();
        // The parameter handler owns a shared pointer back to this node.
        // Break that cycle so ROS/DDS entities die before middleware unload.
        ph.reset();
    }
}

void Driver::restart() {
    RCLCPP_ERROR(get_logger(), "Restarting driver");
    stop();
    start();
    if(camRunning) {
        return;
    } else {
        RCLCPP_ERROR(get_logger(), "Restarting driver failed.");
    }
}

void Driver::saveCalib() {
    if(!device || device->isClosed()) {
        throw std::runtime_error("Cannot save calibration: device is not connected");
    }
    auto calibHandler = device->readCalibration();
    std::stringstream savePath;
    savePath << "/tmp/" << device->getDeviceId().c_str() << "_calibration.json";
    RCLCPP_INFO(get_logger(), "Saving calibration to: %s", savePath.str().c_str());
    calibHandler.eepromToJsonFile(savePath.str());
}

void Driver::loadCalib(const std::string& path) {
    RCLCPP_INFO(get_logger(), "Reading calibration from: %s", path.c_str());
    dai::CalibrationHandler cH(path);
    pipeline->setCalibrationData(cH);
}

void Driver::saveCalibCB(const Trigger::Request::SharedPtr /*req*/, Trigger::Response::SharedPtr res) {
    try {
        saveCalib();
        res->success = true;
    } catch(const std::exception& error) {
        res->success = false;
        res->message = error.what();
        RCLCPP_ERROR(get_logger(), "Saving calibration failed: %s", error.what());
    }
}

void Driver::savePipeline() {
    if(!device || !pipeline) {
        throw std::runtime_error("Cannot save pipeline: no pipeline has been configured");
    }
    if(device->isClosed()) {
        throw std::runtime_error("Cannot save pipeline: device is not connected; start the driver before saving");
    }
    std::stringstream savePath;
    // Use the cached identity; serialization itself still needs a live device.
    savePath << "/tmp/" << device->getDeviceInfo().getDeviceId() << "_pipeline.json";
    const auto schema = pipeline->serializeToJson()["pipeline"];
    RCLCPP_INFO(get_logger(), "Saving pipeline schema to: %s", savePath.str().c_str());
    std::ofstream file;
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.open(savePath.str());
    file << schema;
    file.close();
}

void Driver::savePipelineCB(const Trigger::Request::SharedPtr /*req*/, Trigger::Response::SharedPtr res) {
    try {
        savePipeline();
        res->success = true;
    } catch(const std::exception& error) {
        res->success = false;
        res->message = error.what();
        RCLCPP_ERROR(get_logger(), "Saving pipeline failed: %s", error.what());
    }
}

void Driver::startCB(const Trigger::Request::SharedPtr /*req*/, Trigger::Response::SharedPtr res) {
    start();
    res->success = true;
}
void Driver::stopCB(const Trigger::Request::SharedPtr /*req*/, Trigger::Response::SharedPtr res) {
    stop();
    res->success = true;
}
void Driver::getDeviceType() {
    startDevice();
    platform = device->getPlatform();
    auto boardID = device->readCalibration2().getEepromData().boardName;
    RCLCPP_DEBUG(get_logger(), "Board ID: %s", boardID.c_str());
    pipeline = std::make_shared<dai::Pipeline>(device);
    deviceName = device->getDeviceName();
    RCLCPP_INFO(get_logger(), "Device type: %s", deviceName.c_str());
    for(auto& sensor : device->getCameraSensorNames()) {
        RCLCPP_DEBUG(get_logger(), "Socket %d - %s", static_cast<int>(sensor.first), sensor.second.c_str());
    }
    // not working on OAK4 right now
    if(platform == dai::Platform::RVC2) {
        auto ir_drivers = device->getIrDrivers();
        if(ir_drivers.empty()) {
            RCLCPP_DEBUG(get_logger(), "Device has no IR drivers");
        } else {
            RCLCPP_DEBUG(get_logger(), "IR Drivers present");
        }
    }
}

void Driver::createPipeline() {
    generator = std::make_unique<pipeline_gen::PipelineGenerator>();
    const auto autoCalibrationMode = ph->getPipelineAutoCalibrationMode();
    if(!autoCalibrationMode.empty()) {
        pipeline->setAutoCalibrationMode(utils::parsePipelineAutoCalibrationMode(autoCalibrationMode));
    }
    if(!ph->getParam<std::string>("i_external_calibration_path").empty()) {
        loadCalib(ph->getParam<std::string>("i_external_calibration_path"));
    }
    generator->createPipeline(shared_from_this(), device, pipeline, ph->getParam<bool>("i_rs_compat"));
    if(ph->getParam<bool>("i_pipeline_dump")) {
        savePipeline();
    }
    if(ph->getParam<bool>("i_calibration_dump")) {
        saveCalib();
    }
}

void Driver::setupQueues() {}

void Driver::startDevice() {
    rclcpp::Rate r(1.0);
    while(rclcpp::ok() && !camRunning) {
        auto deviceId = ph->getParam<std::string>("i_device_id");
        auto ip = ph->getParam<std::string>("i_ip");
        auto usb_id = ph->getParam<std::string>("i_usb_port_id");
        try {
            if(deviceId.empty() && ip.empty() && usb_id.empty()) {
                RCLCPP_INFO(get_logger(), "No ip/ID specified, connecting to the next available device.");
                auto info = dai::Device::getAnyAvailableDevice();
                auto speed = ph->getUSBSpeed();
                device = std::make_shared<dai::Device>(std::get<1>(info), speed);
                camRunning = true;
            } else {
                std::vector<dai::DeviceInfo> availableDevices = dai::Device::getAllAvailableDevices();
                if(availableDevices.size() == 0) {
                    // autodiscovery might not work so try connecting via IP directly if set
                    if(!ip.empty()) {
                        dai::DeviceInfo info(ip);
                        RCLCPP_INFO(this->get_logger(), "No devices detected by autodiscovery, trying to connect to device via IP: %s", ip.c_str());
                        availableDevices.push_back(info);
                    } else {
                        throw std::runtime_error("No devices detected!");
                    }
                }
                dai::UsbSpeed speed = ph->getUSBSpeed();
                for(const auto& info : availableDevices) {
                    if(!deviceId.empty() && info.getDeviceId() == deviceId) {
                        RCLCPP_INFO(get_logger(), "Connecting to the device using ID: %s", deviceId.c_str());
                        if(info.state == X_LINK_UNBOOTED || info.state == X_LINK_BOOTLOADER || info.state == X_LINK_GATE) {
                            device = std::make_shared<dai::Device>(info, speed);
                            camRunning = true;
                        } else if(info.state == X_LINK_BOOTED || info.state == X_LINK_GATE_BOOTED) {
                            throw std::runtime_error("Device is already booted in different process.");
                        }
                    } else if(!ip.empty() && info.name == ip) {
                        RCLCPP_INFO(get_logger(), "Connecting to the device using ip: %s", ip.c_str());
                        if(info.state == X_LINK_UNBOOTED || info.state == X_LINK_BOOTLOADER || info.state == X_LINK_GATE) {
                            device = std::make_shared<dai::Device>(info);
                            camRunning = true;
                        } else if(info.state == X_LINK_BOOTED || info.state == X_LINK_GATE_BOOTED) {
                            throw std::runtime_error("Device is already booted in different process...");
                        }
                    } else if(!usb_id.empty() && info.name == usb_id) {
                        RCLCPP_INFO(get_logger(), "Connecting to the device using USB ID: %s", usb_id.c_str());
                        if(info.state == X_LINK_UNBOOTED || info.state == X_LINK_BOOTLOADER || info.state == X_LINK_GATE) {
                            device = std::make_shared<dai::Device>(info, speed);
                            camRunning = true;
                        } else if(info.state == X_LINK_BOOTED || info.state == X_LINK_GATE_BOOTED) {
                            throw std::runtime_error("Device is already booted in different process.");
                        }
                    } else {
                        RCLCPP_INFO(get_logger(), "Ignoring device info: ID: %s, Name: %s", info.getDeviceId().c_str(), info.name.c_str());
                    }
                }
            }
        } catch(const std::runtime_error& e) {
            RCLCPP_ERROR(get_logger(), "%s", e.what());
        }
        r.sleep();
    }

    RCLCPP_INFO(get_logger(), "Driver with ID: %s and Name: %s connected!", device->getDeviceId().c_str(), device->getDeviceInfo().name.c_str());
    auto protocol = device->getDeviceInfo().getXLinkDeviceDesc().protocol;

    if(protocol != XLinkProtocol_t::X_LINK_TCP_IP) {
        auto speed = usbStrings[static_cast<int32_t>(device->getUsbSpeed())];
        RCLCPP_INFO(get_logger(), "USB SPEED: %s", speed.c_str());
    } else {
        RCLCPP_INFO(get_logger(),
                    "PoE device detected. Consider enabling low bandwidth for specific image topics (see "
                    "Readme->DepthAI ROS Driver->Specific device configurations).");
    }
}

void Driver::setIR() {
    bool hasIR = true;
    if(platform == dai::Platform::RVC2) {
        hasIR = !device->getIrDrivers().empty();
    }
    if(ph->getParam<bool>("i_enable_ir") && hasIR) {
        float laserdotIntensity = ph->getParam<float>("r_laser_dot_intensity");
        float floodlightIntensity = ph->getParam<float>("r_floodlight_intensity");
        device->setIrLaserDotProjectorIntensity(laserdotIntensity);
        device->setIrFloodLightIntensity(floodlightIntensity);
    }
}

rcl_interfaces::msg::SetParametersResult Driver::parameterCB(const std::vector<rclcpp::Parameter>& params) {
    for(const auto& p : params) {
        bool hasIR = true;
        if(platform == dai::Platform::RVC2) {
            hasIR = !device->getIrDrivers().empty();
        }
        if(ph->getParam<bool>("i_enable_ir") && hasIR) {
            if(p.get_name() == ph->getFullParamName("r_laser_dot_intensity")) {
                float laserdotIntensity = p.get_value<float>();
                device->setIrLaserDotProjectorIntensity(laserdotIntensity);
            } else if(p.get_name() == ph->getFullParamName("r_floodlight_intensity")) {
                float floodlightIntensity = p.get_value<float>();
                device->setIrFloodLightIntensity(floodlightIntensity);
            }
        }
    }
    generator->updateParams(params);
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    return res;
}

}  // namespace depthai_ros_driver
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(depthai_ros_driver::Driver);
