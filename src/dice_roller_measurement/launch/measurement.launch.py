from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("dice_roller_measurement"),
        "config",
        "measurement.yaml",
    )

    return LaunchDescription([
        Node(
            package="dice_roller_measurement",
            executable="dice_roller_measurement_node",
            name="dice_roller_measurement",
            output="screen",
            parameters=[config],
        ),
    ])
