^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package depthai_ros_driver
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Release active cameras when a component is unloaded while its ROS container remains running.
* Cancel startup safely when ROS shuts down while waiting for unavailable hardware.
* Stage parameter updates while stopped and apply them on the next start without accessing a closed device.
* Serialize lifecycle and SDK operations, and report startup failures without terminating the component.
* Add regressions for live component unload/reload, shutdown during startup, and stopped-state configuration.
* Reject H264/H265-to-raw configurations before starting the pipeline; preserve compressed packet publication and MJPEG decoding.
* Test correction of rejected configurations through staged parameters and start_driver, and verify live FFmpeg timestamps.
