"""Check feature bounds and acquisition headers through the real ROS component."""
import math
import struct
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
from depthai_ros_msgs_v3.msg import TrackedFeature, TrackedFeatures
from sensor_msgs.msg import CameraInfo, Image, PointCloud2


def generate_test_description():
    return launch.LaunchDescription([
        ComposableNodeContainer(name='feature_bounds', namespace='',
            package='rclcpp_components', executable='component_container', output='screen',
            composable_node_descriptions=[ComposableNode(package='depthai_filters_v3',
                plugin='depthai_filters::Features3D', name='features3d')]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestFeatureBounds(unittest.TestCase):
    def test_fractional_nonfinite_and_border_coordinates(self):
        rclpy.init()
        node = rclpy.create_node('feature_bounds_observer')
        received = []
        subscription = node.create_subscription(PointCloud2, '/features', received.append, 10)
        publishers = [node.create_publisher(kind, topic, 10) for kind, topic in (
            (Image, '/stereo/image_raw'), (CameraInfo, '/stereo/camera_info'),
            (TrackedFeatures, '/feature_tracker/tracked_features'))]
        try:
            pixels = np.arange(48, dtype='<u2').reshape(6, 8) + 1000
            depth = Image(height=6, width=8, encoding='16UC1', step=16, data=pixels.tobytes())
            info = CameraInfo(height=6, width=8, k=[400., 0., 4., 0., 390., 3., 0., 0., 1.])
            positions = [(0., 0.), (7., 5.), (1.25, 2.75), (-.25, 1.), (1., -.25),
                         (-1., 1.), (8., 1.), (1., 6.), (float('nan'), 1.),
                         (1., float('nan')), (float('inf'), 1.), (1., float('-inf'))]
            features = TrackedFeatures()
            for index, (x, y) in enumerate(positions):
                feature = TrackedFeature(id=index)
                feature.position.x, feature.position.y = x, y
                features.features.append(feature)
            for msg in (depth, info, features):
                msg.header.frame_id = 'source_optical'
                msg.header.stamp.sec = 123
            deadline = time.monotonic() + 10
            while not received and time.monotonic() < deadline:
                for publisher, msg in zip(publishers, (depth, info, features)):
                    publisher.publish(msg)
                rclpy.spin_once(node, timeout_sec=.1)
            self.assertTrue(received)
            cloud = received[-1]
            self.assertEqual(cloud.header, depth.header)
            self.assertEqual(cloud.width, len(positions))
            for index, (x, y) in enumerate(positions):
                with self.subTest(x=x, y=y):
                    point = struct.unpack_from('<fff', cloud.data, index * cloud.point_step)
                    if index < 3:
                        z = float(pixels[int(y), int(x)]) * .001
                        for actual, expected in zip(point, ((x - 4.) * z / 400., (y - 3.) * z / 390., z)):
                            self.assertAlmostEqual(actual, expected, places=6)
                    else:
                        self.assertTrue(all(math.isnan(value) for value in point), point)
        finally:
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
