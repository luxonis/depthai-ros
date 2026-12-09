^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package depthai_ros_driver
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.5.0 (2026-12-02)
------------------
* Require DepthAI 3.12.0 or newer; rebuild downstream C++ consumers for ABI and package-specific header installation changes.
* Add driver.i_output_rotation_deg for clockwise 0/90/180/270-degree output rotation, with matching CameraInfo, optical frames and NN/tracking/RGB-D inputs.
* Preserve native stereo inputs and optimize eligible RVC2 half turns; add i_native_sensor_orientation and i_enable_default_output controls. RVC2 rotation can reduce throughput and resample pixels.
* Reject unsupported thermal and full-resolution rotation configurations; fix rotation boundaries, encoder alignment and buffer sizing.
* Add local NN archive selection with i_nn_archive and honor archive image types, aspect ratios and resize modes.
* Add configurable TF prefixes and model/IMU selection with legacy frame aliases; isolate multicamera launch arguments and expose camera selection.
* Fix raw/encoded stream routing, synchronized compression, RVC4 NV12 and disparity encoding, H265 codec labels and recoverable image conversion failures.
* Reject H264/H265-to-raw configurations at startup; retain compressed publication and MJPEG decoding.
* Release cameras on component unload, cancel startup on shutdown, and report startup failures without terminating the component; apply stopped-state parameter changes on the next start.
* Fix RealSense infrared enable flags, native spatial-inference alignment, feature-tracker stream stalls and supported RVC4 IMU fusion rates.
* Add a stereo focal-length override, correct platform-specific decimation sizing, and publish VIO linear velocity from SDK Odometry.
* Rename the standalone executable from driver_node to driver and register it through rclcpp_components; update scripts that invoke it directly.
