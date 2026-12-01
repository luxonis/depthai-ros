"""A running component must release its camera without ROS context shutdown."""
import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from launch_ros.actions import ComposableNodeContainer
from composition_interfaces.srv import LoadNode, UnloadNode
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

DEVICE = os.getenv('DEPTHAI_ROTATION_TEST_DEVICE', '')


def generate_test_description():
    return launch.LaunchDescription([
        ComposableNodeContainer(name='unload_container', namespace='',
            package='rclcpp_components', executable='component_container', output='screen'),
        launch_testing.actions.ReadyToTest(),
    ])


@unittest.skipUnless(DEVICE, 'Select a hardware device explicitly')
class TestLiveComponentUnload(unittest.TestCase):
    def test_camera_can_be_reopened_after_component_unload(self):
        rclpy.init()
        node = rclpy.create_node('unload_observer')
        loader = node.create_client(LoadNode, '/unload_container/_container/load_node')
        unloader = node.create_client(UnloadNode, '/unload_container/_container/unload_node')
        try:
            self.assertTrue(loader.wait_for_service(timeout_sec=10))
            self.assertTrue(unloader.wait_for_service(timeout_sec=10))
            for index in range(2):
                with self.subTest(index=index):
                    name = 'unload_camera_' + str(index)
                    selection = 'driver.i_ip' if '.' in DEVICE else 'driver.i_device_id'
                    values = [(selection, DEVICE), ('driver.i_enable_ir', False),
                              ('driver.i_publish_tf_from_calibration', False),
                              ('pipeline_gen.i_pipeline_type', 'RGB'),
                              ('pipeline_gen.i_enable_imu', False)]
                    parameters = [Parameter(name=key, value=ParameterValue(
                        type=ParameterType.PARAMETER_BOOL if isinstance(value, bool) else ParameterType.PARAMETER_STRING,
                        **({'bool_value': value} if isinstance(value, bool) else {'string_value': value})))
                        for key, value in values]
                    request = LoadNode.Request(package_name='depthai_ros_driver_v3',
                        plugin_name='depthai_ros_driver::Driver', node_name=name, parameters=parameters)
                    future = loader.call_async(request)
                    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
                    self.assertIsNotNone(future.result())
                    self.assertTrue(future.result().success, future.result().error_message)
                    unique_id = future.result().unique_id
                    count = 0

                    def receive(message):
                        nonlocal count
                        if message.data:
                            count += 1

                    sub = node.create_subscription(Image, '/' + name + '/rgb/image_raw',
                                                   receive, qos_profile_sensor_data)
                    ready = node.create_client(Trigger, '/' + name + '/stop_driver')
                    try:
                        self.assertTrue(ready.wait_for_service(timeout_sec=30))
                        deadline = time.monotonic() + 15
                        while count < 10 and time.monotonic() < deadline:
                            rclpy.spin_once(node, timeout_sec=.1)
                        self.assertGreaterEqual(count, 10)
                        future = unloader.call_async(UnloadNode.Request(unique_id=unique_id))
                        rclpy.spin_until_future_complete(node, future, timeout_sec=20)
                        self.assertIsNotNone(future.result())
                        self.assertTrue(future.result().success, future.result().error_message)
                        # Drain buffered DDS samples, then require SDK publication
                        # to stop while the empty ROS container remains alive.
                        deadline = time.monotonic() + 1
                        while time.monotonic() < deadline:
                            rclpy.spin_once(node, timeout_sec=.1)
                        previous = count
                        deadline = time.monotonic() + 1
                        while time.monotonic() < deadline:
                            rclpy.spin_once(node, timeout_sec=.1)
                        self.assertEqual(count, previous)
                    finally:
                        node.destroy_client(ready)
                        node.destroy_subscription(sub)
                    time.sleep(3)  # USB bootloader recovery before opening again.
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_container_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
