"""Verify real IMU data with platform defaults, including RVC4 orientation."""
import math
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
from sensor_msgs.msg import Imu
from rcl_interfaces.srv import GetParameters

DEVICE = os.getenv('DEPTHAI_ROTATION_TEST_DEVICE', '')
PLATFORM = os.getenv('DEPTHAI_PLATFORM', '')


@launch_testing.markers.keep_alive
def generate_test_description():
    actions = []
    if DEVICE:
        params = {'driver.i_ip' if '.' in DEVICE else 'driver.i_device_id': DEVICE,
                  'driver.i_enable_ir': False, 'driver.i_publish_tf_from_calibration': False,
                  'pipeline_gen.i_pipeline_type': 'RGB'}
        requested = os.getenv('DEPTHAI_IMU_TEST_ROTATION_RATE')
        if requested:
            params['imu.i_rot_freq'] = int(requested)
        actions.append(ComposableNodeContainer(name='imu_defaults', namespace='',
            package='rclcpp_components', executable='component_container', output='screen',
            composable_node_descriptions=[ComposableNode(package='depthai_ros_driver_v3',
                plugin='depthai_ros_driver::Driver', name='oak', parameters=[params])]))
    return launch.LaunchDescription(actions + [launch_testing.actions.ReadyToTest()])


@unittest.skipUnless(DEVICE, 'Select a hardware device explicitly')
class TestImuDefaults(unittest.TestCase):
    def test_samples_and_rotation_defaults(self):
        rclpy.init()
        node = rclpy.create_node('imu_default_test')
        messages = []
        subscription = node.create_subscription(Imu, '/oak/imu/data', messages.append, qos_profile_sensor_data)
        try:
            deadline = time.monotonic() + 35
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                if len(messages) >= 20:
                    q = messages[-1].orientation
                    if PLATFORM != 'rvc4' or abs(sum(v*v for v in (q.x, q.y, q.z, q.w)) - 1) < .02:
                        break
            self.assertGreaterEqual(len(messages), 20)
            msg = messages[-1]
            self.assertTrue(all(math.isfinite(v) for v in (msg.linear_acceleration.x,
                msg.linear_acceleration.y, msg.linear_acceleration.z)))
            self.assertGreater(sum(v*v for v in (msg.linear_acceleration.x,
                msg.linear_acceleration.y, msg.linear_acceleration.z)), 1)
            if PLATFORM == 'rvc4':
                q = msg.orientation
                self.assertAlmostEqual(sum(v*v for v in (q.x, q.y, q.z, q.w)), 1, delta=.02)
                self.assertGreaterEqual(msg.orientation_covariance[0], 0)
                client = node.create_client(GetParameters, '/oak/get_parameters')
                self.assertTrue(client.wait_for_service(timeout_sec=5))
                future = client.call_async(GetParameters.Request(names=['imu.i_rot_freq', 'imu.i_enable_rotation']))
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                self.assertIsNotNone(future.result())
                self.assertEqual(future.result().values[0].integer_value, 200)
                self.assertTrue(future.result().values[1].bool_value)
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
@unittest.skipUnless(DEVICE, 'Select a hardware device explicitly')
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
