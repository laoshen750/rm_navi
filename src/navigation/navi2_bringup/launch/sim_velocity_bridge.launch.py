import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('navi2'),
        'params',
        'sim_velocity_bridge.yaml',
    )

    return LaunchDescription([
        Node(
            package='navi2',
            executable='sim_velocity_bridge.py',
            name='sim_velocity_bridge',
            parameters=[config],
            output='screen',
        ),
    ])
