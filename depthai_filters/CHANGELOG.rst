^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package depthai_filters
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.5.0 (2026-12-02)
------------------
* Publish WLS depth as 16UC1 millimetres with configurable disparity_scale; handle invalid depths and rotated stereo baselines.
* Enable the WLS launch example, fix rectified topic routing, and expose disparity scaling.
* Validate feature coordinates before depth lookup and stamp 3D feature clouds with the source depth timestamp.
* Fix the feature-tracker example height for RVC4.
* Update message_filters headers and subscriber QoS, support both cv_bridge header layouts, and install headers under a package-specific include directory.
