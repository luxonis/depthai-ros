#include "depthai_ros_driver/driver.hpp"

#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <thread>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai_bridge/OutputRotation.hpp"
#include "depthai_bridge/TFPublisher.hpp"
#include "depthai_bridge/depthaiUtility.hpp"
#include "depthai_ros_driver/pipeline/pipeline_generator.hpp"
#include "depthai_ros_driver/utils.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/version.h"
#include "tf2_ros/static_transform_broadcaster.h"

namespace depthai_ros_driver {

Driver::Driver(const rclcpp::NodeOptions& options) : Driver(options, true) {}

Driver::Driver(const rclcpp::NodeOptions& options, bool autoStart) : rclcpp::Node("driver", options) {
    //  Since we cannot use shared_from this before the object is initialized, we need to use a timer to start the device.
    // to prevent starting multiple times when not using static executor
    if(autoStart && !starting) {
        startTimer = this->create_wall_timer(std::chrono::seconds(1), [this]() {
            startTimer->cancel();
            // A component may be unloaded before its ROS context shuts down.
            // Register after shared ownership exists and never retain a raw
            // pointer (or keep the component alive through its own context).
            std::weak_ptr<Driver> weakSelf = std::static_pointer_cast<Driver>(shared_from_this());
            rclcpp::on_shutdown(
                [weakSelf]() {
                    if(auto driver = weakSelf.lock()) driver->stop();
                },
                get_node_base_interface()->get_context());
            start();
            if(!rclcpp::ok(get_node_base_interface()->get_context())) return;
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
            setIrEmitterSrv = this->create_service<std_srvs::srv::SetBool>(
                "~/set_ir_emitter", std::bind(&Driver::setIrEmitterCB, this, std::placeholders::_1, std::placeholders::_2), rclcpp::ServicesQoS(), srvGroup);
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
            setIrEmitterSrv = this->create_service<std_srvs::srv::SetBool>(
                "~/set_ir_emitter",
                std::bind(&Driver::setIrEmitterCB, this, std::placeholders::_1, std::placeholders::_2),
                rclcpp::ServicesQoS().get_rmw_qos_profile(),
                srvGroup);
#endif

            diagSub =
                this->create_subscription<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10, std::bind(&Driver::diagCB, this, std::placeholders::_1));
            if(camRunning) RCLCPP_INFO(get_logger(), "Driver ready!");
        });
    }
}
Driver::~Driver() {
    if(startTimer) startTimer->cancel();
    stop();
}

void Driver::onConfigure() {
    std::lock_guard<std::recursive_mutex> lock(lifecycleMutex);
    // Defer this observer handle until shared_from_this() has the real owning
    // control block. Helpers must not keep their enclosing Driver alive.
    if(!nodeHandle) nodeHandle = std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*) {});
    ph = std::make_unique<param_handlers::DriverParamHandler>(nodeHandle, "driver");
    ph->declareParams();
    if(!getDeviceType()) return;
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
        tfPub = std::make_unique<depthai_bridge::TFPublisher>(nodeHandle,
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
        rotationTfPub = std::make_unique<tf2_ros::StaticTransformBroadcaster>(nodeHandle);
        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        auto prefix = depthai_bridge::resolveFramePrefix(ph->getParam<std::string>("i_tf_prefix"), get_name());
        for(const auto& camera : device->getConnectedCameraFeatures()) {
            auto socket = depthai_bridge::getSocketName(camera.socket, device->getDeviceName(), ph->getParam<bool>("i_rs_compat"));
            auto tf = rotation.transform(depthai_bridge::getOpticalFrameName(prefix, socket, ph->getParam<bool>("i_rs_compat")));
            tf.header.stamp = now();
            transforms.push_back(tf);
        }
        rotationTfPub->sendTransform(transforms);
    }
    pipeline->start();
    camRunning = true;
    const auto* rosDistro = std::getenv("ROS_DISTRO");
    RCLCPP_WARN(get_logger(),
                "If you detect any issues with %s release, please report "
                "issues to GH: https://github.com/luxonis/depthai-ros/issues/719",
                rosDistro != nullptr ? rosDistro : "the current ROS");
}

void Driver::diagCB(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
    std::lock_guard<std::recursive_mutex> lock(lifecycleMutex);
    if(!camRunning || !ph) return;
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

bool Driver::start() {
    std::lock_guard<std::recursive_mutex> lock(lifecycleMutex);
    if(camRunning) {
        RCLCPP_INFO(get_logger(), "Driver already running!");
        return true;
    }
    if(!rclcpp::ok(get_node_base_interface()->get_context())) return false;
    RCLCPP_INFO(get_logger(), "Starting driver.");
    startError.clear();
    starting = true;
    try {
        onConfigure();
        if(!camRunning) startError = "Driver startup cancelled";
    } catch(const std::exception& error) {
        startError = error.what();
        if(rclcpp::ok(get_node_base_interface()->get_context())) RCLCPP_ERROR(get_logger(), "Driver startup failed: %s", startError.c_str());
    }
    starting = false;
    if(!camRunning) stop();
    return camRunning;
}

void Driver::stop() {
    std::lock_guard<std::recursive_mutex> lock(lifecycleMutex);
    const bool wasRunning = camRunning.exchange(false);
    // Keep callback owners alive until every SDK host thread has finished,
    // including when startup failed partway through configuration.
    if(pipeline) {
        try {
            pipeline->stop();
        } catch(const std::exception& error) {
            RCLCPP_ERROR(get_logger(), "Stopping pipeline failed: %s", error.what());
        }
        try {
            pipeline->wait();
        } catch(const std::exception& error) {
            RCLCPP_ERROR(get_logger(), "Waiting for pipeline shutdown failed: %s", error.what());
        }
    }
    generator.reset();
    pipeline.reset();
    if(device) {
        try {
            device->close();
        } catch(const std::exception& error) {
            RCLCPP_ERROR(get_logger(), "Closing device failed: %s", error.what());
        }
        device.reset();
    }
    tfPub.reset();
    rotationTfPub.reset();
    if(rclcpp::ok(get_node_base_interface()->get_context())) {
        RCLCPP_INFO(get_logger(), wasRunning ? "Driver stopped!" : "Driver already stopped!");
    } else {
        ph.reset();
    }
}

void Driver::restart() {
    std::lock_guard<std::recursive_mutex> lock(lifecycleMutex);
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
    std::lock_guard<std::recursive_mutex> lock(lifecycleMutex);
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
    std::lock_guard<std::recursive_mutex> lock(lifecycleMutex);
    if(!device || !pipeline || device->isClosed()) {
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

void Driver::setIrEmitterCB(const std_srvs::srv::SetBool::Request::SharedPtr req, std_srvs::srv::SetBool::Response::SharedPtr res) {
    std::lock_guard<std::recursive_mutex> lock(lifecycleMutex);
    if(!camRunning || !device || device->isClosed()) {
        res->success = false;
        res->message = "Device is not running";
        return;
    }
    try {
        if(platform == dai::Platform::RVC2 && device->getIrDrivers().empty()) {
            res->success = false;
            res->message = "Device has no IR drivers";
            return;
        }
        const float laser = req->data ? ph->getParam<float>("r_laser_dot_intensity") : 0.0f;
        const float flood = req->data ? ph->getParam<float>("r_floodlight_intensity") : 0.0f;
        device->setIrLaserDotProjectorIntensity(laser);
        device->setIrFloodLightIntensity(flood);
        res->success = true;
        res->message = req->data ? "IR emitter enabled" : "IR emitter disabled";
    } catch(const std::exception& error) {
        res->success = false;
        res->message = error.what();
    }
}

void Driver::startCB(const Trigger::Request::SharedPtr /*req*/, Trigger::Response::SharedPtr res) {
    std::lock_guard<std::recursive_mutex> lock(lifecycleMutex);
    res->success = start();
    res->message = res->success ? "Driver started" : startError;
    if(res->success) RCLCPP_INFO(get_logger(), "Driver ready!");
}
void Driver::stopCB(const Trigger::Request::SharedPtr /*req*/, Trigger::Response::SharedPtr res) {
    stop();
    res->success = true;
}
bool Driver::getDeviceType() {
    if(!startDevice()) return false;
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
    return true;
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
    generator->createPipeline(nodeHandle, device, pipeline, ph->getParam<bool>("i_rs_compat"));
    if(ph->getParam<bool>("i_pipeline_dump")) {
        savePipeline();
    }
    if(ph->getParam<bool>("i_calibration_dump")) {
        saveCalib();
    }
}

void Driver::setupQueues() {}

bool Driver::startDevice() {
    const auto context = get_node_base_interface()->get_context();
    bool connected = false;
    // Bound discovery so failed restarts release the lifecycle mutex.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while(rclcpp::ok(context) && !connected && std::chrono::steady_clock::now() < deadline) {
        auto deviceId = ph->getParam<std::string>("i_device_id");
        auto ip = ph->getParam<std::string>("i_ip");
        auto usb_id = ph->getParam<std::string>("i_usb_port_id");
        try {
            if(deviceId.empty() && ip.empty() && usb_id.empty()) {
                RCLCPP_INFO(get_logger(), "No ip/ID specified, connecting to the next available device.");
                auto info = dai::Device::getAnyAvailableDevice();
                if(!rclcpp::ok(context)) return false;
                if(!std::get<0>(info)) throw std::runtime_error("No devices detected!");
                auto speed = ph->getUSBSpeed();
                device = std::make_shared<dai::Device>(std::get<1>(info), speed);
                connected = true;
            } else {
                std::vector<dai::DeviceInfo> availableDevices = dai::Device::getAllAvailableDevices();
                if(!rclcpp::ok(context)) return false;
                if(availableDevices.empty() && ip.empty()) {
                    throw std::runtime_error("No devices detected!");
                }
                auto canConnectState = [](XLinkDeviceState_t state) {
                    return state == X_LINK_ANY_STATE || state == X_LINK_UNBOOTED || state == X_LINK_BOOTLOADER || state == X_LINK_GATE;
                };
                dai::UsbSpeed speed = ph->getUSBSpeed();
                for(const auto& info : availableDevices) {
                    if(!deviceId.empty() && info.getDeviceId() == deviceId) {
                        RCLCPP_INFO(get_logger(), "Connecting to the device using ID: %s", deviceId.c_str());
                        if(canConnectState(info.state)) {
                            device = std::make_shared<dai::Device>(info, speed);
                            connected = true;
                            break;
                        } else if(info.state == X_LINK_BOOTED || info.state == X_LINK_GATE_BOOTED) {
                            throw std::runtime_error("Device is already booted in different process.");
                        }
                    } else if(!ip.empty() && info.name == ip) {
                        RCLCPP_INFO(get_logger(), "Connecting to the device using ip: %s", ip.c_str());
                        if(canConnectState(info.state)) {
                            device = std::make_shared<dai::Device>(info);
                            connected = true;
                            break;
                        } else if(info.state == X_LINK_BOOTED || info.state == X_LINK_GATE_BOOTED) {
                            throw std::runtime_error("Device is already booted in different process...");
                        }
                    } else if(!usb_id.empty() && info.name == usb_id) {
                        RCLCPP_INFO(get_logger(), "Connecting to the device using USB ID: %s", usb_id.c_str());
                        if(canConnectState(info.state)) {
                            device = std::make_shared<dai::Device>(info, speed);
                            connected = true;
                            break;
                        } else if(info.state == X_LINK_BOOTED || info.state == X_LINK_GATE_BOOTED) {
                            throw std::runtime_error("Device is already booted in different process.");
                        }
                    } else {
                        RCLCPP_INFO(get_logger(), "Ignoring device info: ID: %s, Name: %s", info.getDeviceId().c_str(), info.name.c_str());
                    }
                }
                // Autodiscovery can miss PoE/RVC4 devices or see only other local devices; fall back to direct IP.
                if(!connected && !ip.empty()) {
                    dai::DeviceInfo info(ip);
                    RCLCPP_INFO(this->get_logger(), "Device %s not found by autodiscovery, trying direct IP connection.", ip.c_str());
                    device = std::make_shared<dai::Device>(info);
                    connected = true;
                }
            }
        } catch(const std::runtime_error& e) {
            if(rclcpp::ok(context)) RCLCPP_ERROR(get_logger(), "%s", e.what());
        }
        // Context shutdown callbacks may be waiting for lifecycleMutex. Poll the
        // context rather than using Context::sleep_for(), which wakes after them.
        for(int i = 0; !connected && i < 10 && rclcpp::ok(context); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    if(!connected || !rclcpp::ok(context)) {
        RCLCPP_ERROR(get_logger(), "Device discovery failed; update device parameters and retry start_driver.");
        return false;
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
    return true;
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
    rcl_interfaces::msg::SetParametersResult res;
    // ROS invokes this while holding its parameter mutex. Never wait for a
    // transition which may itself be declaring/reading parameters.
    std::unique_lock<std::recursive_mutex> lock(lifecycleMutex, std::try_to_lock);
    if(!lock.owns_lock()) {
        res.successful = false;
        res.reason = "Driver is starting or stopping; retry the parameter update";
        return res;
    }
    res.successful = true;
    // Keep updates in the ROS parameter store for the next start. Do not touch
    // closed devices, absent generators, or a partially constructed pipeline.
    if(!camRunning || starting) return res;
    try {
        for(const auto& p : params) {
            if((p.get_name() == ph->getFullParamName("r_laser_dot_intensity") || p.get_name() == ph->getFullParamName("r_floodlight_intensity"))
               && ph->getParam<bool>("i_enable_ir")) {
                if(platform == dai::Platform::RVC2 && device->getIrDrivers().empty()) continue;
                if(p.get_name() == ph->getFullParamName("r_laser_dot_intensity")) {
                    device->setIrLaserDotProjectorIntensity(p.get_value<float>());
                } else {
                    device->setIrFloodLightIntensity(p.get_value<float>());
                }
            }
        }
        generator->updateParams(params);
    } catch(const std::exception& error) {
        res.successful = false;
        res.reason = error.what();
    }
    return res;
}

}  // namespace depthai_ros_driver
#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(depthai_ros_driver::Driver);
