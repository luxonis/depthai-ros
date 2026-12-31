import importlib.util
import logging
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


ROOT = Path(__file__).resolve().parents[2]


def load_launch(package, filename):
    path = ROOT / package.removesuffix('_v3') / 'launch' / filename
    if package == 'depthai_ros_driver' and not path.is_file():
        raise unittest.SkipTest('Driver launch source is unavailable in this package checkout')
    spec = importlib.util.spec_from_file_location('test_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class DescriptionLaunchTest(unittest.TestCase):
    def test_realsense_infrared_flags_match_socket_topic_names(self):
        module = load_launch('depthai_ros_driver', 'driver.launch.py')
        for infra1, infra2 in ((False, False), (True, False), (False, True), (True, True)):
            with self.subTest(infra1=infra1, infra2=infra2), tempfile.TemporaryDirectory() as logs, \
                 patch.dict(os.environ, ROS_LOG_DIR=logs), \
                 patch.object(module, 'get_package_share_directory', side_effect=lambda package: str(ROOT / package.removesuffix('_v3'))), \
                 patch.object(module, 'ComposableNode') as node, \
                 patch.object(module, 'ComposableNodeContainer'), patch.object(module, 'IncludeLaunchDescription'):
                context = self.context(module, rs_compat='true', enable_infra1=str(infra1).lower(),
                                       enable_infra2=str(infra2).lower())
                module.launch_setup(context)
                driver = next(call.kwargs for call in node.call_args_list if call.kwargs.get('plugin') == 'depthai_ros_driver::Driver')
                depth = next(p['depth'] for p in driver['parameters'] if isinstance(p, dict) and 'depth' in p)
                self.assertEqual(depth['i_left_rect_publish_topic'], infra2)
                self.assertEqual(depth['i_right_rect_publish_topic'], infra1)

    def test_multiple_driver_includes_keep_independent_default_prefixes(self):
        path = ROOT / 'depthai_ros_driver/launch/driver.launch.py'
        if not path.is_file():
            self.skipTest('Driver launch source is unavailable')
        try:
            get_package_share_directory('depthai_ros_driver')
        except PackageNotFoundError:
            self.skipTest('Driver package installation is unavailable')
        prefixes = []

        def record_node(**kwargs):
            if kwargs.get('plugin') == 'depthai_ros_driver::Driver':
                params = next(p['driver'] for p in kwargs['parameters'] if isinstance(p, dict) and 'driver' in p)
                prefixes.append(params['i_tf_prefix'])
            return ComposableNode(**kwargs)

        cases = [
            ([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
              launch_arguments={'name': name, 'rsp_use_composition': 'false', 'use_rviz': 'false'}.items())
              for name in ('front', 'rear')], ['front', 'rear']),
            ([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
              launch_arguments={'name': 'front', 'tf_prefix': 'custom',
                                'rsp_use_composition': 'false', 'use_rviz': 'false'}.items())], ['custom']),
            ([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path.parent / 'example_multicam.launch.py')),
              launch_arguments={'camera_names': 'front,rear', 'rgbd_name': 'none',
                                'rsp_use_composition': 'false', 'use_rviz': 'false'}.items())], ['front', 'rear']),
        ]
        # Execute the real include/scoping actions and description expansion;
        # only starting ROS processes is suppressed in this device-free regression.
        for includes, expected in cases:
            prefixes.clear()
            with self.subTest(expected=expected), tempfile.TemporaryDirectory() as logs, \
                 patch.dict(os.environ, ROS_LOG_DIR=logs), \
                 patch('launch.logging.get_logger', return_value=logging.getLogger(__name__)), \
                 patch('launch_ros.actions.Node.execute', return_value=None), \
                 patch('launch_ros.actions.ComposableNodeContainer.execute', return_value=None), \
                 patch('launch_ros.descriptions.ComposableNode', side_effect=record_node):
                service = LaunchService()
                service.include_launch_description(LaunchDescription(includes))
                self.assertEqual(service.run(), 0)
            self.assertEqual(prefixes, expected)

    def context(self, module, **values):
        context = LaunchContext()
        context.launch_configurations.update(values)
        for action in module.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        return context

    def test_driver_launch_forwards_selection_and_defers_initial_imu(self):
        for filename in ('driver.launch.py', 'driver_as_part_of_a_robot.launch.py'):
            for calibration in ('true', 'false'):
                with self.subTest(filename=filename, calibration=calibration), tempfile.TemporaryDirectory() as logs:
                    module = load_launch('depthai_ros_driver', filename)
                    with patch.dict(os.environ, ROS_LOG_DIR=logs), \
                         patch.object(module, 'get_package_share_directory', side_effect=lambda package: str(ROOT / package.removesuffix('_v3'))), \
                         patch.object(module, 'ComposableNode') as node, \
                         patch.object(module, 'ComposableNodeContainer'), \
                         patch.object(module, 'LoadComposableNodes'), \
                         patch.object(module, 'IncludeLaunchDescription') as include:
                        context = self.context(module, publish_tf_from_calibration=calibration,
                                               imu_from_descr='true', imu_sensor='BMI', imu_frame='native',
                                               pose_source='board', model_selection='exact', fallback_model='OAK-D',
                                               mesh_model='OAK-D-S2', legacy_frame_aliases='false')
                        module.launch_setup(context)
                        driver = next(call.kwargs for call in node.call_args_list if call.kwargs.get('plugin') == 'depthai_ros_driver::Driver')
                        params = next(p['driver'] for p in driver['parameters'] if isinstance(p, dict) and 'driver' in p)
                        if calibration == 'true':
                            self.assertEqual(params['i_tf_imu_sensor'], 'BMI')
                            self.assertEqual(params['i_tf_imu_frame'], 'native')
                            for key, value in dict(pose_source='board', model_selection='exact', fallback_model='OAK-D',
                                                   mesh_model='OAK-D-S2', legacy_frame_aliases='false').items():
                                self.assertEqual(params['i_tf_' + key], value)
                        else:
                            self.assertFalse(params['i_publish_tf_from_calibration'])
                        if filename == 'driver.launch.py':
                            passed = dict(include.call_args.kwargs['launch_arguments'])
                            self.assertEqual(passed['has_imu'], 'false' if calibration == 'true' else 'auto')
                            for key, value in dict(pose_source='board', model_selection='exact', fallback_model='OAK-D',
                                                   mesh_model='OAK-D-S2', legacy_frame_aliases='false').items():
                                self.assertEqual(passed[key].perform(context), value)
                            sensor = passed['imu_sensor']
                            if not isinstance(sensor, str):
                                sensor = sensor.perform(context)
                            self.assertEqual(sensor, '' if calibration == 'true' else 'BMI')

    def test_driver_description_imu_axes_match_report_axes(self):
        module = load_launch('depthai_ros_driver', 'driver.launch.py')
        for requested, expected in ((None, 'optical'), ('auto', 'optical'),
                                    ('native', 'native'), ('optical', 'optical')):
            with self.subTest(imu_frame=requested), tempfile.TemporaryDirectory() as logs, \
                 patch.dict(os.environ, ROS_LOG_DIR=logs), \
                 patch.object(module, 'get_package_share_directory', side_effect=lambda package: str(ROOT / package.removesuffix('_v3'))), \
                 patch.object(module, 'ComposableNode'), \
                 patch.object(module, 'ComposableNodeContainer'), \
                 patch.object(module, 'IncludeLaunchDescription') as include:
                values = dict(publish_tf_from_calibration='false', pose_source='board',
                              camera_model='OAK-D-S2', imu_sensor='BMI')
                if requested is not None:
                    values['imu_frame'] = requested
                context = self.context(module, **values)
                module.launch_setup(context)
                passed = dict(include.call_args.kwargs['launch_arguments'])
                frame = passed['imu_frame']
                if not isinstance(frame, str):
                    frame = frame.perform(context)
                self.assertEqual(frame, expected)

    def test_description_launch_forwards_has_imu_and_rejects_failure(self):
        module = load_launch('depthai_descriptions', 'urdf_launch.py')
        with tempfile.TemporaryDirectory() as logs, patch.dict(os.environ, ROS_LOG_DIR=logs), \
             patch.object(module, 'get_package_share_directory', return_value=str(ROOT / 'depthai_descriptions')), \
             patch.object(module.subprocess, 'run') as run, patch.object(module, 'Node'), \
             patch.object(module, 'LoadComposableNodes'), patch.object(module, 'ComposableNode'):
            context = self.context(module, camera_model='OAK-D-S2', use_base_descr='true',
                                   has_imu='true', imu_sensor='BMI')
            run.return_value.returncode = 0
            run.return_value.stderr = ''
            run.return_value.stdout = '<robot name="test"><link name="base"/></robot>'
            module.launch_setup(context)
            command = run.call_args.args[0]
            self.assertIn('has_imu:=true', command)
            self.assertIn('imu_sensor:=BMI', command)
            self.assertIn('use_base_descr:=true', command)
            run.return_value.returncode = 2
            run.return_value.stderr = 'bad chip'
            with self.assertRaisesRegex(RuntimeError, 'bad chip'):
                module.launch_setup(context)


if __name__ == '__main__':
    unittest.main()
