^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package depthai_filters_v3
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.5.0 (2026-12-02)
------------------
* Reject fractional negative and nonfinite feature coordinates before converting them to depth pixel indices.
* Publish WLS depth as 16UC1 millimetres using an explicit disparity_scale parameter and OpenCV fixed-point disparity units.
* Validate disparity scaling and invalid depth values, and account for rotated stereo projection baselines.
* Enable the WLS launch example and correct its rectified image topic routing; expose the disparity scale as a launch argument.
* Use a feature-tracker example height compatible with RVC4 hardware constraints.
* Bounds-check feature depth lookups and stamp 3D feature clouds with the source depth timestamp.
* Update message_filters headers and subscriber QoS, support both cv_bridge header layouts, and install headers in a package-specific directory.
* Add regression tests for WLS metric depth units.
