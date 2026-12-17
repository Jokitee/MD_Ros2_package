import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("mindvision_camera")
    params_file = os.path.join(pkg_share, "config", "camera_params.yaml")

    camera_node = Node(
        package="mindvision_camera",
        executable="mindvision_camera_node",
        name="mindvision_camera_node",
        output="screen",
        parameters=[params_file],
        respawn=True,
        respawn_delay=1.0,
    )

    return LaunchDescription([camera_node])

