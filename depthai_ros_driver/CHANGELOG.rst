^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package depthai_ros_driver_v3
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.5.0 (2026-12-02)
------------------
* Use reliable subscribers in image-integrity tests and document QoS selection for large image payloads.
* Match RealSense infrared enable flags to their advertised topics and honor the host-alignment setting for native spatial inference.
* Require DepthAI 3.12.0 or newer; rebuild downstream C++ consumers for the changed driver ABI.
* Add driver.i_output_rotation_deg for clockwise 0, 90, 180 and 270 degree output rotation with matching CameraInfo and optical frames.
* Keep stereo matching and alignment inputs native, and rotate NN, feature-tracker and RGB-D consumer inputs consistently.
* Use sensor readout for eligible RVC2 half turns, respecting native board orientation and consumers that require native inputs.
* Handle rotation boundaries, platform sampling offsets, encoder alignment and output buffer sizing; reject unsupported thermal and full-resolution rotation configurations.
* Document that RVC2 output rotation can reduce throughput and resample color or mono pixels.
* Add local NN archive selection and honor archive image types, aspect ratios and resize modes when rotating inference inputs.
* Add configurable TF prefixes and board/model/IMU description policies, preserving legacy frame aliases.
* Isolate multicamera launch arguments, expose camera selection and remove the unavailable object-publisher executable from the example.
* Separate raw and encoded image links and use encoded payloads for synchronized compression.
* Normalize RVC4 encoder inputs to NV12, convert Q6 disparity for encoding, and preserve native raw branches and full-resolution NV12 output.
* Propagate the selected FFmpeg codec so H265 packets are labelled correctly and drop invalid image conversions without terminating publication.
* Limit RVC4 IMU rotation fusion to supported rates and allow sufficient startup time in IMU integration tests.
* Keep camera feature-tracker streams active, use a safe RVC4 grayscale conversion path and remove callbacks before queue teardown.
* Add an optional stereo focal-length override and platform-specific decimation sizing.
* Consume SDK Odometry for VIO linear velocity and register the standalone driver executable through rclcpp_components.
* Install headers in a package-specific include directory and extend hardware coverage for rotation, calibration, tracking, encoding, output sizes and IMU defaults.
* Release active cameras when a component is unloaded while its ROS container remains running.
* Cancel startup safely when ROS shuts down while waiting for unavailable hardware.
* Stage parameter updates while stopped and apply them on the next start without accessing a closed device.
* Serialize lifecycle and SDK operations, and report startup failures without terminating the component.
* Add regressions for live component unload/reload, shutdown during startup, and stopped-state configuration.
* Reject H264/H265-to-raw configurations before starting the pipeline; preserve compressed packet publication and MJPEG decoding.
* Test correction of rejected configurations through staged parameters and start_driver, and verify live FFmpeg timestamps.
