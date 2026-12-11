from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rm_bt_decision',
            executable='bt_decision',
            name='bt_decision',
            output='screen',
        )
    ])
