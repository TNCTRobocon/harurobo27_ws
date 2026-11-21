import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("arms_grip")
    parameter_file = os.path.join(
        package_share, "config", "arms_grip.yaml"
    )

    return LaunchDescription([
        Node(
            package="arms_grip",
            executable="arms_grip_node",
            name="arms_grip_node",
            output="screen",
            parameters=[parameter_file],
        ),
    ])
