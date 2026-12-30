from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    color_arg = DeclareLaunchArgument(
        'target_color', default_value='red',
        description='red, green or blue')

    detector = Node(
        package='custom_perception',
        executable='color_detector_node.py',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'target_color': LaunchConfiguration('target_color'),
        }],
    )

    follower = Node(
        package='custom_perception',
        executable='target_follower_node.py',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([color_arg, detector, follower])
