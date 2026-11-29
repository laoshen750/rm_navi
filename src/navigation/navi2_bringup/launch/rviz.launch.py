"""Shared viewer for separately launched simulation, LIO and navigation modules."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz_fixed_frame', default_value='camera_init'),
        DeclareLaunchArgument(
            'rviz_config', default_value=os.path.join(
                get_package_share_directory('navi2'), 'config', 'unified.rviz')),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config'),
                       '-f', LaunchConfiguration('rviz_fixed_frame')],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen'),
    ])
