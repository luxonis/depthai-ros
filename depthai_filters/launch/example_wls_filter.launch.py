import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    params_file = LaunchConfiguration("params_file")
    depthai_prefix = get_package_share_directory("depthai_ros_driver")
    name = LaunchConfiguration('name').perform(context)
    
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(depthai_prefix, 'launch', 'driver.launch.py')),
            launch_arguments={"name": name,
                              "params_file": params_file}.items()),

        LoadComposableNodes(
            target_container=name+"_container",
            composable_node_descriptions=[
                    ComposableNode(
                        package='image_proc',
                        plugin='image_proc::RectifyNode',
                        name='rectify_color_node',
                        remappings=[
                            ('image', name+'/left/image_raw'),
                            ('camera_info', name+'/left/camera_info'),
                            ('image_rect', name+'/left_rectified/image_rect')
                        ]
                    ),
                    ComposableNode(
                        package="depthai_filters",
                        plugin="depthai_filters::WLSFilter",
                        parameters=[{'disparity_scale': ParameterValue(
                            LaunchConfiguration('disparity_scale'), value_type=float)}],
                        remappings=[('stereo/image_raw', name+'/stereo/image_raw'),
                                    ('stereo/camera_info', name+'/stereo/camera_info'),
                                    ('left/image_raw', name+'/left_rectified/image_rect')]
                    ),
            ],
        ),

    ]


def generate_launch_description():
    depthai_filters_prefix = get_package_share_directory("depthai_filters")

    declared_arguments = [
        DeclareLaunchArgument("name", default_value="oak"),
        DeclareLaunchArgument("disparity_scale", default_value="8.0",
                              description="Raw units per disparity pixel: RVC2 default 8; RVC4 StereoDepth 64"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(depthai_filters_prefix, 'config', 'wls.yaml')),
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
