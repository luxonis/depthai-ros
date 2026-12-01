import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):

    depthai_prefix = get_package_share_directory("depthai_ros_driver_v3")
    params_file = LaunchConfiguration("params_file")
    camera_names = LaunchConfiguration("camera_names").perform(context).strip()
    cams = [] if camera_names.lower() == 'none' else [name.strip() for name in camera_names.split(',') if name.strip()]
    rgbd_name = LaunchConfiguration("rgbd_name").perform(context).strip()
    if rgbd_name.lower() == 'none':
        rgbd_name = ''
    names = cams + ([rgbd_name] if rgbd_name else [])
    if not names or len(names) != len(set(names)):
        raise ValueError("Select at least one camera and use distinct camera names")
    nodes = []
    i = 0.0
    for cam_name in cams:
        node = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(depthai_prefix, "launch", "driver.launch.py")
            ),
            launch_arguments={
                "name": cam_name,
                "parent_frame": "map",
                "params_file": params_file,
                "cam_pos_y": str(i),
            }.items(),
        )
        nodes.append(GroupAction(actions=[node]))
        i = i + 0.1
    spatial_rgbd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(depthai_prefix, "launch", "rgbd_pcl.launch.py")
        ),
        launch_arguments={
            "name": rgbd_name,
            "parent_frame": "map",
            "params_file": params_file,
            "cam_pos_y": str(-0.1),
        }.items(),
    )

    if rgbd_name:
        nodes.append(GroupAction(actions=[spatial_rgbd]))
    return nodes


def generate_launch_description():

    return LaunchDescription(
        [
            DeclareLaunchArgument("camera_names", default_value="oak_d_w,oak_d_lite",
                                  description="Comma-separated camera node names, or none; select devices in params_file"),
            DeclareLaunchArgument("rgbd_name", default_value="oak_d_pro",
                                  description="Optional additional RGBD camera name; none disables it"),
            DeclareLaunchArgument("params_file", default_value=os.path.join(
                get_package_share_directory("depthai_ros_driver_v3"), "config", "multicam_example.yaml")),
            OpaqueFunction(function=launch_setup),
        ]
    )
