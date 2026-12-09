^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package depthai_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.5.0 (2026-12-02)
------------------
* Require DepthAI 3.12.0 or newer, export the SDK dependency to CMake consumers, and install headers under a package-specific include directory.
* Derive automatic CameraInfo from per-frame crop, resize and distortion data; publish rectified calibration separately.
* Add rotation helpers for calibration and optical frames, and shared model/IMU resolution with configurable TF prefixes and legacy aliases.
* Fix disparity baseline units and use the default three-bit subpixel scale (1/8 pixel).
* Fix MJPEG decoding and RGB conversion, validate image buffers, and reject unsupported raw H264/H265 decoding.
* Correct FFmpeg packet dimensions and preserve 64-bit nanosecond timestamps.
* Publish SDK Odometry linear velocity in the child frame and propagate headers to nested IMU and magnetic-field messages.

3.4.0 (2026-08-18)
------------------
* Fixes for ROS lyrical
* Add OAK-4-PRO-W to tf mappings
* Bringing to parity with develop-old

3.3.0 (2026-06-10)
------------------
* Require DepthAI 3.7.1 packages.
  * Adds telemetry to help us understand how the library is used so we can improve it
  * To opt out set `DEPTHAI_TELEMETRY=0` in the environment

3.2.1 (2026-05-15)
------------------
* Add support for RVC4 IMU magnetometer and rotation vector data.

3.2.0 (2026-05-06)
------------------
* Expose pipeline auto calibration mode through the ROS driver.

3.1.2 (2026-05-05)
------------------
* Require DepthAI 3.6.1 packages.
* Update release preparation defaults for DepthAI 3.6.1.

2.5.3 (2022-08-21)
------------------
* Updated release version
* Merge remote-tracking branch 'origin/main' into ros-release
* Timestamp update (`#129 <https://github.com/luxonis/depthai-ros/issues/129>`_)
  * Updated timestamp style
  * Changed Loglevel Namesapce
* Fixed seg fault in yolo detections
* Updated mobilenet center position
* Fix for spatial detection for noetic (`#120 <https://github.com/luxonis/depthai-ros/issues/120>`_)
  * moved the depthai bridge position of find package
  * Updated condition for spatial detection for ros1
  "
* moved the depthai bridge position of find package (`#115 <https://github.com/luxonis/depthai-ros/issues/115>`_)
* Contributors: Sachin, Sachin Guruswamy

2.5.2 (2022-06-01)
-------------------
* Upgraded examples
* Fixed bugs for Noetic

2.5.1 (2022-05-20)
-------------------
* Fix Build farm issues

2.5.0 (2022-05-20)
-------------------
* Release 2.5.0
* add ament package:
* created Bridge and Coverters to handle images, IMU and camera Info
