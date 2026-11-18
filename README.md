# Depthai ROS Repository
Hi and welcome to the main depthai-ros respository! Here you can find ROS related code for OAK cameras from Luxonis. Don't have one? You can get them [here!](https://shop.luxonis.com/)

You can find the newest documentation [here](https://docs.luxonis.com/software-v3/depthai/ros/)

### C++ compatibility

`ImagePublisher::link()` supplies unencoded images, including when low bandwidth mode is enabled. Use `linkEncoded()` to supply encoded packets to a transport or synchronization node; it supplies unencoded images when no encoder is configured. `linkImage()` is an explicit alias for `link()`.

The bridge and driver compatibility tests compile clients against frozen 3.4.0 headers and link them against the current libraries. They check the original constructor symbols, exported class allocation layouts, and an old inline getter's member offset. Added rotation state is stored outside the release object layouts. These checks assume the same ROS, DepthAI, compiler, and C++ standard-library ABI; they do not guarantee compatibility across changes to those dependencies. Rebuild downstream binaries compiled against intermediate, unreleased develop headers whose layouts differed from 3.4.0.

### Configuration notes

RVC4 IMU rotation fusion uses a maximum of 200 Hz. Higher `imu.i_rot_freq` requests are capped to 200 Hz because requesting 400 Hz can stall IMU output. RVC2 defaults are unchanged.

`example_multicam.launch.py` accepts `camera_names` (comma-separated), `rgbd_name` (`none` disables the additional camera), and `params_file`. Use distinct names and select each device in its named YAML section.

Feature tracker messages use the camera optical frame at every orientation. The feature examples use 640x384 images, including the RVC4 grayscale conversion needed for sustained tracking.

The WLS example publishes `16UC1` depth in millimeters; zero denotes invalid or out-of-range depth. For RVC2 16-bit disparity, set `disparity_scale` to `2^stereo.i_subpixel_fractional_bits` (default 8), or 1 when subpixel is disabled. RVC4 StereoDepth emits 64 raw units per pixel: launch the WLS example with `disparity_scale:=64.0`. `mono8` and `32FC1` disparities are interpreted in pixels. The legacy `max_disparity` parameter remains accepted but no longer scales metric depth.

### Telemetry
We collect some anonymized telemetry to understand how users use the library so we can improve it. This mainly includes which nodes are used most often, how long sessions last, and similar usage information. If you prefer, you can disable telemetry by setting the environment variable `DEPTHAI_TELEMETRY=0`.

