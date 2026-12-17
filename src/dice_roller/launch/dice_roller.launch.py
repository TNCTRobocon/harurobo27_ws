from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('dice_roller'),
        'config',
        'dice_roller.yaml',
    )
    start_test_receiver = LaunchConfiguration('start_test_service_receiver')

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_test_service_receiver',
            default_value='false',
            description='Start the in-package mock START/END Trigger service receiver.',
        ),
        Node(
            package='dice_roller',
            executable='dice_roller_node',
            name='dice_roller_node',
            output='screen',
            parameters=[config],
        ),
        Node(
            package='dice_roller',
            executable='dice_roller_test_service_receiver',
            name='dice_roller_test_service_receiver',
            output='screen',
            parameters=[config],
            condition=IfCondition(start_test_receiver),
        ),
    ])
