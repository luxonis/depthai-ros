Image delivery and subscriber QoS
=================================

Driver image and camera-info publishers use reliable QoS by default. For image
integrity checks or applications that depend on complete image delivery, use
reliable subscribers as well. For example, in rclpy::

    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    image_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    subscription = node.create_subscription(
        Image, '/oak/rgb/image_raw', image_callback, image_qos)

Check the actual publisher and subscriber settings, including any QoS overrides,
with ``ros2 topic info --verbose /oak/rgb/image_raw``. A reliable subscriber
requires a reliable publisher.

``qos_profile_sensor_data`` requests best-effort delivery. It is compatible with
a reliable publisher, but it does not request retransmission of lost fragments.
Large raw images and high-resolution JPEG frames can require many fragments;
losing fragments can discard a whole image while small camera-info messages keep
arriving. An advertised topic or successful driver startup does not establish
that the subscriber receives complete images.

If small metadata arrives but images time out, compare reliable and best-effort
subscribers on the same topic before diagnosing a camera or encoder failure.
Reliable delivery can increase latency or backpressure on a slow connection;
best effort remains useful when dropping frames is acceptable. History depth and
resource limits can still cause whole-frame drops with reliable QoS. Queue depth
alone does not make best-effort delivery reliable.

To reduce bandwidth, lower the configured image size or frame rate, or enable
``rgb.i_low_bandwidth`` together with ``rgb.i_publish_compressed`` before startup.
Subscribe to the corresponding compressed topic with its actual message type:
MJPEG uses ``sensor_msgs/msg/CompressedImage``; H264/H265 use
``ffmpeg_image_transport_msgs/msg/FFMPEGPacket``. These settings are described
with the other sensor parameters in the driver configuration.

Socket-buffer and DDS transport tuning depends on the RMW implementation and
host deployment. This package does not change global kernel buffer settings.
