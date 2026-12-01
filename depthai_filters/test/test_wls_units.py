"""Check metric depth through the actual WLS component and ROS message paths."""
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import numpy as np
import rclpy
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import Image, CameraInfo


def generate_test_description():
    return launch.LaunchDescription([ComposableNodeContainer(name='wls_units', namespace='',
        package='rclcpp_components', executable='component_container', output='screen',
        composable_node_descriptions=[ComposableNode(package='depthai_filters_v3',
            plugin='depthai_filters::WLSFilter', name='wls')]),
        launch_testing.actions.ReadyToTest()])


class TestWlsUnits(unittest.TestCase):
    def test_metric_units_and_invalid_disparities(self):
        rclpy.init()
        node = rclpy.create_node('constant_disparity')
        received = []
        subscription = node.create_subscription(Image, '/wls_filtered', received.append, 10)
        publishers = [node.create_publisher(kind, topic, 10) for kind, topic in (
            (Image, '/stereo/image_raw'), (CameraInfo, '/stereo/camera_info'), (Image, '/left/image_raw'))]
        client = node.create_client(SetParameters, '/wls/set_parameters')
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=15))

            def set_scale(value):
                request = SetParameters.Request(parameters=[Parameter(name='disparity_scale',
                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value))])
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=5)
                self.assertIsNotNone(future.result())
                return future.result().results[0].successful

            self.assertFalse(set_scale(0.0))
            self.assertFalse(set_scale(float('nan')))
            # All positive cases describe exactly 16 pixels of disparity:
            # 400px focal length * .075m baseline / 16px = 1875mm.
            for encoding, dtype, scale, value, expected in (
                ('16UC1', '<u2', 8.0, 128, 1875),
                ('16UC1', '<u2', 32.0, 512, 1875),
                ('16UC1', '<u2', 64.0, 1024, 1875),
                ('mono8', 'u1', 8.0, 16, 1875),
                ('32FC1', '<f4', 8.0, 16, 1875),
                ('16UC1', '<u2', 8.0, 0, 0),
                ('32FC1', '<f4', 8.0, -1, 0),
                ('32FC1', '<f4', 8.0, float('nan'), 0),
                ('16UC1', '<u2', 8.0, 1, 0)):
                self.assertTrue(set_scale(scale))
                for vertical in (False, True):
                    with self.subTest(encoding=encoding, scale=scale, value=value, vertical=vertical):
                        array = np.full((128, 160), value, dtype=dtype)
                        disp = Image(height=128, width=160, encoding=encoding,
                                     step=160*array.itemsize, data=array.tobytes())
                        left = Image(height=128, width=160, encoding='mono8', step=160,
                                     data=np.full((128, 160), 128, dtype='u1').tobytes())
                        info = CameraInfo(height=128, width=160,
                            k=[400., 0., 80., 0., 400., 64., 0., 0., 1.],
                            p=[400., 0., 80., 0. if vertical else -30., 0., 400., 64.,
                               -30. if vertical else 0., 0., 0., 1., 0.])
                        stamp = node.get_clock().now().to_msg()
                        for msg in (disp, info, left):
                            msg.header.stamp = stamp
                            msg.header.frame_id = 'left_optical'
                        received.clear()
                        deadline = time.monotonic() + 5
                        matches = []
                        while time.monotonic() < deadline and not matches:
                            for publisher, msg in zip(publishers, (disp, info, left)):
                                publisher.publish(msg)
                            rclpy.spin_once(node, timeout_sec=.1)
                            matches = [msg for msg in received if msg.header.stamp == stamp]
                        self.assertTrue(matches)
                        output = matches[-1]
                        self.assertEqual(output.encoding, '16UC1')
                        self.assertEqual(output.header.frame_id, 'left_optical')
                        depth = np.ndarray((output.height, output.width), dtype='<u2',
                                           buffer=output.data, strides=(output.step, 2))
                        self.assertTrue(np.all(np.abs(depth[16:-16, 16:-16].astype(float) - expected) <= 2))
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
