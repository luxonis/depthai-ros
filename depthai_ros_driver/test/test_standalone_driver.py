"""`ros2 run depthai_ros_driver_v3 driver` must load its pipeline plugin and stream."""
import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from launch_ros.actions import Node
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

DEVICE = os.getenv('DEPTHAI_ROTATION_TEST_DEVICE', '')


@launch_testing.markers.keep_alive
def generate_test_description():
    actions = []
    if DEVICE:
        params = {'driver.i_ip' if '.' in DEVICE else 'driver.i_device_id': DEVICE,
                  'driver.i_publish_tf_from_calibration': False, 'pipeline_gen.i_pipeline_type': 'RGB'}
        actions.append(Node(package='depthai_ros_driver_v3', executable='driver', name='oak',
                            output='screen', parameters=[params]))
    return launch.LaunchDescription(actions + [launch_testing.actions.ReadyToTest()])


@unittest.skipUnless(DEVICE, 'Select a hardware device explicitly')
class TestStandaloneDriver(unittest.TestCase):
    def test_images_arrive(self):
        rclpy.init()
        node = rclpy.create_node('standalone_driver_observer')
        images = []
        subscription = node.create_subscription(Image, '/oak/rgb/image_raw', images.append, qos_profile_sensor_data)
        try:
            deadline = time.monotonic() + 30
            while len(images) < 10 and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
            self.assertGreaterEqual(len(images), 10)
        finally:
            node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
@unittest.skipUnless(DEVICE, 'Select a hardware device explicitly')
class TestShutdown(unittest.TestCase):
    def test_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
