from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('dice_roller'),
        'config',
        'dice_roller.yaml',
    )
    return LaunchDescription([
        Node(
            package='dice_roller',
            executable='dice_roller_test_service_receiver',
            name='dice_roller_test_service_receiver',
            output='screen',
            parameters=[config],
        ),
    ])
