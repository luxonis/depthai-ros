import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    depthai_prefix = get_package_share_directory("depthai_ros_driver")
    default_params = os.path.join(depthai_prefix, "config", "nav2_vio_rgbd.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("name", default_value="oak"),
            DeclareLaunchArgument("parent_frame", default_value="base_link"),
            DeclareLaunchArgument("params_file", default_value=default_params),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(depthai_prefix, "launch", "driver.launch.py")
                ),
                launch_arguments={
                    "name": LaunchConfiguration("name"),
                    "parent_frame": LaunchConfiguration("parent_frame"),
                    "params_file": LaunchConfiguration("params_file"),
                    "use_rviz": LaunchConfiguration("use_rviz"),
                }.items(),
            ),
        ]
    )
