from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            'web_port',
            default_value='8080',
            description='HTTP port for the smartphone web GUI.',
        ),
        DeclareLaunchArgument(
            'web_bind_address',
            default_value='0.0.0.0',
            description='Address on which the web server listens.',
        ),
        DeclareLaunchArgument(
            'advertise_ip',
            default_value='',
            description='IP address embedded in the QR code. Empty means auto-detect.',
        ),
        DeclareLaunchArgument(
            'selection_service_name',
            default_value='/weed_pointer/set_selection',
            description='ROS 2 service receiving complete selection snapshots.',
        ),
        DeclareLaunchArgument(
            'dice_service_name',
            default_value='/weed_pointer/set_dice_faces',
            description='ROS 2 service receiving the selected left/right dice faces.',
        ),
        DeclareLaunchArgument(
            'service_timeout_sec',
            default_value='2.0',
            description='Timeout for one ROS 2 service request.',
        ),
    ]

    node = Node(
        package='weed_pointer',
        executable='weed_pointer_node',
        name='weed_pointer',
        output='screen',
        parameters=[{
            'web_port': LaunchConfiguration('web_port'),
            'web_bind_address': LaunchConfiguration('web_bind_address'),
            'advertise_ip': LaunchConfiguration('advertise_ip'),
            'selection_service_name': LaunchConfiguration('selection_service_name'),
            'dice_service_name': LaunchConfiguration('dice_service_name'),
            'service_timeout_sec': LaunchConfiguration('service_timeout_sec'),
        }],
    )

    return LaunchDescription(arguments + [node])
