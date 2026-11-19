# Depthai ROS Repository
Hi and welcome to the main depthai-ros respository! Here you can find ROS related code for OAK cameras from Luxonis. Don't have one? You can get them [here!](https://shop.luxonis.com/)

You can find the newest documentation [here](https://docs.luxonis.com/software-v3/depthai/ros/)

### C++ compatibility

This release changes the C++ ABI of the bridge and driver. Rebuild downstream C++ packages against the updated headers and libraries.

DepthAI 3.12.0 or newer is required, including when using an installed SDK instead of the bundled submodule.

### Output rotation

Output rotation runs on the device. On RVC2, quarter-turn rotation can substantially reduce throughput, particularly when RGBD, rectified images and feature tracking run together. In a combined 30 FPS workload, 90-degree output delivered approximately 5 FPS compared with 28 FPS at 0 degrees. Use native output orientation when throughput is critical; there is no automatic host-rotation fallback.

### Encoded output

H264/H265 require `i_publish_compressed: true` and publish FFmpeg packets. To publish decoded raw images through the driver's low-bandwidth path, use MJPEG. Unsupported H264/H265-to-raw configurations are rejected at startup instead of publishing empty images. Correct the parameters and call `start_driver` to retry; parameters changed while stopped are applied on the next start.

### Telemetry
We collect some anonymized telemetry to understand how users use the library so we can improve it. This mainly includes which nodes are used most often, how long sessions last, and similar usage information. If you prefer, you can disable telemetry by setting the environment variable `DEPTHAI_TELEMETRY=0`.

