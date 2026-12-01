"""Exercise encoded transport links through Sync; select hardware explicitly."""
import os
import time
import unittest

import cv2
import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import numpy as np
import rclpy
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from ffmpeg_image_transport_msgs.msg import FFMPEGPacket

# Compare transport payloads using the driver's reliable publisher QoS.
TEST_QOS = QoSProfile(depth=10)
DEVICE = os.getenv("DEPTHAI_ROTATION_TEST_DEVICE", "")
PROFILE = int(os.getenv("DEPTHAI_LINK_TEST_PROFILE", "4"))
ANGLE = int(os.getenv("DEPTHAI_ROTATION_TEST_ANGLE", "90"))
COMPRESSED = os.getenv("DEPTHAI_LINK_TEST_COMPRESSED", "1") == "1"


@launch_testing.markers.keep_alive
def generate_test_description():
    actions = []
    if DEVICE:
        params = {
            "driver.i_ip" if "." in DEVICE else "driver.i_device_id": DEVICE,
            "driver.i_enable_ir": False,
            "driver.i_output_rotation_deg": ANGLE,
            "driver.i_publish_tf_from_calibration": False,
            "pipeline_gen.i_pipeline_type": "RGB",
            "pipeline_gen.i_enable_imu": False,
            "pipeline_gen.i_enable_sync": True,
            "rgb.i_synced": True,
            "rgb.i_width": 640,
            "rgb.i_height": 384,
            "rgb.i_low_bandwidth": True,
            "rgb.i_low_bandwidth_profile": PROFILE,
            "rgb.i_low_bandwidth_ffmpeg_encoder": "libx265" if PROFILE == 3 else "libx264",
            "rgb.i_publish_compressed": COMPRESSED,
        }
        actions.append(ComposableNodeContainer(
            name="synced_compression", namespace="", package="rclcpp_components",
            executable="component_container", output="screen",
            composable_node_descriptions=[ComposableNode(
                package="depthai_ros_driver_v3", plugin="depthai_ros_driver::Driver",
                name="oak", parameters=[params])]))
    return launch.LaunchDescription(actions + [launch_testing.actions.ReadyToTest()])


@unittest.skipUnless(DEVICE, "Set DEPTHAI_ROTATION_TEST_DEVICE for hardware integration")
class TestSyncedCompression(unittest.TestCase):
    def test_transport_delivers_encoded_or_decoded_images_and_calibration(self, proc_output):
        rclpy.init()
        node = rclpy.create_node("synced_compression_test")
        messages, counts = {}, {}

        def receive(key, msg):
            messages[key] = msg
            counts[key] = counts.get(key, 0) + 1

        cls = Image if not COMPRESSED else CompressedImage if PROFILE == 4 else FFMPEGPacket
        subscriptions = [node.create_subscription(
            cls, "/oak/rgb/image_raw" + ("/compressed" if COMPRESSED else ""),
            lambda msg: receive("image", msg), TEST_QOS),
            node.create_subscription(CameraInfo, "/oak/rgb/camera_info",
                                     lambda msg: receive("info", msg), TEST_QOS)]
        try:
            if not COMPRESSED and PROFILE != 4:
                proc_output.assertWaitFor(
                    "Raw decoding of H264/H265 is unsupported; set i_publish_compressed=true or use MJPEG",
                    timeout=30, stream="stderr")
                # Configuration rejection must leave the process alive for
                # parameter correction, without publishing invalid images.
                from rcl_interfaces.srv import GetParameters, SetParameters
                from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
                from std_srvs.srv import Trigger
                client = node.create_client(GetParameters, "/oak/get_parameters")
                self.assertTrue(client.wait_for_service(timeout_sec=10))
                future = client.call_async(GetParameters.Request(names=["rgb.i_publish_compressed"]))
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                self.assertIsNotNone(future.result())
                self.assertFalse(future.result().values[0].bool_value)
                deadline = time.monotonic() + 2
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.1)
                self.assertEqual(messages, {})
                setter = node.create_client(SetParameters, "/oak/set_parameters")
                self.assertTrue(setter.wait_for_service(timeout_sec=5))
                future = setter.call_async(SetParameters.Request(parameters=[Parameter(
                    name="rgb.i_low_bandwidth_profile",
                    value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=4))]))
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                self.assertIsNotNone(future.result())
                self.assertTrue(future.result().results[0].successful)
                starter = node.create_client(Trigger, "/oak/start_driver")
                self.assertTrue(starter.wait_for_service(timeout_sec=5))
                future = starter.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=30)
                self.assertIsNotNone(future.result())
                self.assertTrue(future.result().success, future.result().message)
                # Continue below and require valid decoded MJPEG images from the
                # corrected configuration, without restarting the ROS component.
            deadline = time.monotonic() + 45
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if len(counts) == 2 and min(counts.values()) >= 10:
                    break
            self.assertEqual(set(messages), {"image", "info"})
            self.assertGreaterEqual(min(counts.values()), 5)
            image, info = messages["image"], messages["info"]
            expected = (384, 640) if ANGLE % 180 else (640, 384)
            self.assertEqual((info.width, info.height), expected)
            self.assertEqual(image.header.frame_id, info.header.frame_id)
            self.assertEqual(image.header.frame_id.endswith("_rotated"), bool(ANGLE))
            self.assertGreater(len(image.data), 0)
            if isinstance(image, CompressedImage):
                pixels = cv2.imdecode(np.frombuffer(image.data, dtype=np.uint8), cv2.IMREAD_COLOR)
                self.assertIsNotNone(pixels)
                self.assertEqual((pixels.shape[1], pixels.shape[0]), expected)
            else:
                self.assertEqual((image.width, image.height), expected)
                if isinstance(image, FFMPEGPacket):
                    self.assertEqual(image.encoding, "libx265" if PROFILE == 3 else "libx264")
                else:
                    self.assertEqual(len(image.data), image.step * image.height)
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
@unittest.skipUnless(DEVICE, "Set DEPTHAI_ROTATION_TEST_DEVICE for hardware integration")
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
