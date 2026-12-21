"""Features must stream at every mounting angle, at the default 640x400 that the RVC4 tracker does not accept."""
import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import rclpy
from rclpy.qos import qos_profile_sensor_data
from depthai_ros_msgs_v3.msg import TrackedFeatures
from sensor_msgs.msg import Image, CameraInfo
from std_srvs.srv import Trigger

DEVICE = os.getenv('DEPTHAI_ROTATION_TEST_DEVICE', '')
ANGLE = int(os.getenv('DEPTHAI_ROTATION_TEST_ANGLE', '0'))


@launch_testing.markers.keep_alive
def generate_test_description():
    actions = []
    if DEVICE:
        params = {'driver.i_ip' if '.' in DEVICE else 'driver.i_device_id': DEVICE,
                  'driver.i_enable_ir': False, 'driver.i_publish_tf_from_calibration': False,
                  'driver.i_output_rotation_deg': ANGLE, 'pipeline_gen.i_enable_imu': False,
                  'pipeline_gen.i_pipeline_type': 'RGB', 'rgb.i_width': 640,
                  'rgb.i_height': 400, 'rgb.i_enable_feature_tracker': True}
        actions.append(ComposableNodeContainer(name='feature_camera', namespace='',
            package='rclcpp_components', executable='component_container', output='screen',
            composable_node_descriptions=[ComposableNode(package='depthai_ros_driver_v3',
                plugin='depthai_ros_driver::Driver', name='oak', parameters=[params])]))
    return launch.LaunchDescription(actions + [launch_testing.actions.ReadyToTest()])


@unittest.skipUnless(DEVICE, 'Select a hardware device explicitly')
class TestFeatureCamera(unittest.TestCase):
    @unittest.skipUnless(ANGLE == 0, 'Restart stress runs once per device')
    def test_restart_while_frames_are_arriving(self):
        rclpy.init()
        node = rclpy.create_node('feature_restart_observer')
        counts = {'image': 0, 'features': 0}

        def receive(key):
            counts[key] += 1

        subscriptions = [node.create_subscription(kind, topic,
            lambda msg, k=key: receive(k), qos_profile_sensor_data)
            for key, kind, topic in (
                ('image', Image, '/oak/rgb/image_raw'),
                ('features', TrackedFeatures, '/oak/rgb_feature_tracker/tracked_features'))]
        try:
            clients = [node.create_client(Trigger, '/oak/' + action + '_driver') for action in ('stop', 'start')]
            for client in clients:
                self.assertTrue(client.wait_for_service(timeout_sec=15))
            for cycle in range(3):
                with self.subTest(cycle=cycle):
                    deadline = time.monotonic() + 30
                    while min(counts.values()) < 30 and time.monotonic() < deadline:
                        rclpy.spin_once(node, timeout_sec=.1)
                    self.assertGreaterEqual(min(counts.values()), 30, counts)
                    for client in clients:
                        future = client.call_async(Trigger.Request())
                        rclpy.spin_until_future_complete(node, future, timeout_sec=20)
                        self.assertIsNotNone(future.result())
                        self.assertTrue(future.result().success)
                    counts.update(image=0, features=0)
            deadline = time.monotonic() + 30
            while min(counts.values()) < 30 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
            self.assertGreaterEqual(min(counts.values()), 30, counts)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    def test_camera_images_and_features_continue(self):
        rclpy.init()
        node = rclpy.create_node('feature_camera_observer')
        samples, counts = {}, {}

        def receive(key, message):
            counts[key] = counts.get(key, 0) + 1
            # RVC2 can track nothing for seconds in a plain scene.
            if key != 'features' or message.features:
                samples[key] = message

        subscriptions = [node.create_subscription(kind, topic,
            lambda msg, k=key: receive(k, msg), qos_profile_sensor_data)
            for key, kind, topic in (
                ('image', Image, '/oak/rgb/image_raw'), ('info', CameraInfo, '/oak/rgb/camera_info'),
                ('features', TrackedFeatures, '/oak/rgb_feature_tracker/tracked_features'))]
        try:
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                if len(samples) == 3 and min(counts.values()) >= 30:
                    break
            self.assertEqual(len(samples), 3, counts)
            self.assertGreaterEqual(min(counts.values()), 30, counts)
            size = (400, 640) if ANGLE % 180 else (640, 400)
            self.assertEqual((samples['image'].width, samples['image'].height), size)
            self.assertEqual((samples['info'].width, samples['info'].height), size)
            self.assertEqual(len({msg.header.frame_id for msg in samples.values()}), 1)
            self.assertEqual(samples['image'].header.frame_id.endswith('_rotated'), bool(ANGLE))
            for feature in samples['features'].features:
                self.assertGreaterEqual(feature.position.x, 0)
                self.assertGreaterEqual(feature.position.y, 0)
                self.assertLess(feature.position.x, size[0])
                self.assertLess(feature.position.y, size[1])
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
@unittest.skipUnless(DEVICE, 'Select a hardware device explicitly')
class TestShutdown(unittest.TestCase):
    def test_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
