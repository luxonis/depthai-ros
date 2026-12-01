"""Verify color, disparity and rectified encoder branches on selected hardware."""
import os
import re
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
from sensor_msgs.msg import CameraInfo, CompressedImage
from ffmpeg_image_transport_msgs.msg import FFMPEGPacket

# Encoded-payload checks require reliable fragment delivery.
TEST_QOS = QoSProfile(depth=10)
DEVICE = os.getenv('DEPTHAI_ROTATION_TEST_DEVICE', '')
ANGLE = int(os.getenv('DEPTHAI_ROTATION_TEST_ANGLE', '90'))
PROFILE = int(os.getenv('DEPTHAI_ENCODER_TEST_PROFILE', '4'))
CODEC = 'libx265' if PROFILE == 3 else 'libx264'
ROLES = ('rgb', 'stereo', 'left', 'right')


@launch_testing.markers.keep_alive
def generate_test_description():
    actions = []
    if DEVICE:
        params = {'driver.i_ip' if '.' in DEVICE else 'driver.i_device_id': DEVICE,
                  'driver.i_output_rotation_deg': ANGLE, 'driver.i_enable_ir': False,
                  'driver.i_publish_tf_from_calibration': False,
                  'pipeline_gen.i_enable_imu': False, 'pipeline_gen.i_enable_rgbd': False,
                  'stereo.i_output_disparity': True, 'stereo.i_subpixel': False,
                  'stereo.i_aligned': False}
        for role in ROLES:
            params.update({role + '.i_width': 640, role + '.i_height': 384, role + '.i_fps': 10.0})
            prefix = 'stereo.i_' + role + '_rect_' if role in ('left', 'right') else role + '.i_'
            params.update({prefix + 'low_bandwidth': True, prefix + 'publish_compressed': True,
                           prefix + 'low_bandwidth_profile': PROFILE,
                           prefix + 'low_bandwidth_ffmpeg_encoder': CODEC})
            if role in ('left', 'right'):
                params[prefix + 'publish_topic'] = True
        actions.append(ComposableNodeContainer(name='encoded_outputs', namespace='',
            package='rclcpp_components', executable='component_container', output='screen',
            composable_node_descriptions=[ComposableNode(package='depthai_ros_driver_v3',
                plugin='depthai_ros_driver::Driver', name='oak', parameters=[params])]))
    return launch.LaunchDescription(actions + [launch_testing.actions.ReadyToTest()])


@unittest.skipUnless(DEVICE, 'Select a hardware device explicitly')
class TestEncodedOutputs(unittest.TestCase):
    def test_packets_and_calibration(self):
        rclpy.init()
        node = rclpy.create_node('encoded_output_observer')
        samples, counts, streams = {}, {}, {}

        def receive(key, message):
            samples[key] = message
            counts[key] = counts.get(key, 0) + 1
            if key.endswith('/packet'):
                streams.setdefault(key, bytearray()).extend(message.data)

        subscriptions = []
        try:
            for role in ROLES:
                topic = '/oak/' + (role + '_rectified' if role in ('left', 'right') else role)
                for kind, suffix, msg_type in (
                    ('packet', '/image_raw/compressed', CompressedImage if PROFILE == 4 else FFMPEGPacket),
                    ('info', '/camera_info', CameraInfo)):
                    key = role + '/' + kind
                    subscriptions.append(node.create_subscription(msg_type, topic + suffix,
                        lambda msg, k=key: receive(k, msg), TEST_QOS))
            deadline = time.monotonic() + 55
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                if len(counts) == 8 and min(counts.values()) >= 10:
                    break
            self.assertEqual(len(counts), 8, counts)
            self.assertGreaterEqual(min(counts.values()), 5, counts)
            expected = (384, 640) if ANGLE % 180 else (640, 384)
            for role in ROLES:
                with self.subTest(role=role):
                    msg, info = samples[role + '/packet'], samples[role + '/info']
                    self.assertEqual((info.width, info.height), expected)
                    self.assertEqual(msg.header.frame_id, info.header.frame_id)
                    self.assertEqual(info.header.frame_id.endswith('_rotated'), bool(ANGLE))
                    self.assertGreater(info.k[0], 0)
                    self.assertGreater(info.k[4], 0)
                    self.assertTrue(msg.data)
                    if PROFILE == 4:
                        decoded = cv2.imdecode(np.frombuffer(msg.data, dtype='u1'), cv2.IMREAD_COLOR)
                        self.assertIsNotNone(decoded)
                        self.assertEqual((decoded.shape[1], decoded.shape[0]), expected)
                    else:
                        self.assertEqual(msg.pts, msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec)
                        self.assertEqual(msg.encoding, CODEC)
                        self.assertEqual((msg.width, msg.height), expected)
                        units = re.split(b'\x00\x00\x00?\x01', bytes(streams[role + '/packet']))[1:]
                        types = {((unit[0] >> 1) & 63) if PROFILE == 3 else unit[0] & 31
                                 for unit in units if unit}
                        self.assertTrue(types & ({32, 33, 34} if PROFILE == 3 else {7, 8}), types)
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
@unittest.skipUnless(DEVICE, 'Select a hardware device explicitly')
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
