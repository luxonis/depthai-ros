import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    depthai_prefix = get_package_share_directory("depthai_ros_driver")
    default_params = os.path.join(depthai_prefix, "config", "multicam_poe.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=default_params),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(depthai_prefix, "launch", "driver.launch.py")
                ),
                launch_arguments={
                    "name": "cam_front",
                    "parent_frame": "base_link",
                    "cam_pos_x": "0.25",
                    "params_file": LaunchConfiguration("params_file"),
                    "use_rviz": "false",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(depthai_prefix, "launch", "driver.launch.py")
                ),
                launch_arguments={
                    "name": "cam_rear",
                    "parent_frame": "base_link",
                    "cam_pos_x": "-0.25",
                    "cam_yaw": "3.14159",
                    "params_file": LaunchConfiguration("params_file"),
                    "use_rviz": "false",
                }.items(),
            ),
        ]
    )
