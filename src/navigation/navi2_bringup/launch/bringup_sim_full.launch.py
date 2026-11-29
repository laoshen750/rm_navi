#!/usr/bin/env python3
"""
统一仿真启动文件 - 整合 Gazebo、Point-LIO、GICP 和 Navigation2 / ROGMap
一键启动完整的仿真导航系统
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    GroupAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # ========== 获取包路径 ==========
    pb_rm_simulation_dir = get_package_share_directory('pb_rm_simulation')
    point_lio_dir = get_package_share_directory('point_lio')
    navi2_dir = get_package_share_directory('navi2')
    gicp_dir = get_package_share_directory('icp_relocalization')
    msg_convert_dir = get_package_share_directory('msg_convert')

    # ========== Launch 参数 ==========
    world_type = LaunchConfiguration('world', default='RMUC')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    use_rviz = LaunchConfiguration('rviz', default='true')

    # Point-LIO 配置
    point_lio_config = LaunchConfiguration(
        'point_lio_config',
        default=os.path.join(point_lio_dir, 'config', 'mid360_sim.yaml')
    )

    # Navigation2 配置
    map_yaml = LaunchConfiguration(
        'map',
        default=os.path.join(navi2_dir, 'maps', '2026/rmuc2026.yaml')
    )
    nav2_params = LaunchConfiguration(
        'params_file',
        default=os.path.join(navi2_dir, 'params', 'sentry1.yaml')
    )
    rviz_config = LaunchConfiguration(
        'rviz_config',
        default=os.path.join(navi2_dir, 'config', 'unified.rviz')
    )

    # ========== 声明 Launch 参数 ==========
    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value='RMUC',
        description='Choose world type: RMUC, RMUL, or yosemite'
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz for visualization'
    )

    declare_point_lio_config_cmd = DeclareLaunchArgument(
        'point_lio_config',
        default_value=os.path.join(point_lio_dir, 'config', 'mid360_sim.yaml'),
        description='Path to Point-LIO config file'
    )

    declare_map_cmd = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(navi2_dir, 'maps', '2026/rmuc2026.yaml'),
        description='Full path to map file for navigation'
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(navi2_dir, 'params', 'sentry1.yaml'),
        description='Full path to Nav2 params file'
    )

    # ========== 1. 启动 Gazebo 仿真环境 ==========
    gazebo_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pb_rm_simulation_dir, 'launch', 'rm_simulation.launch.py')
        ),
        launch_arguments={
            'world': world_type,
            'use_sim_time': use_sim_time,
            'rviz': 'false',  # 使用统一的 RViz 配置
        }.items()
    )

    # ========== 2. 启动 Point-LIO (延迟5秒等待 Gazebo 就绪) ==========
    point_lio_launch = TimerAction(
        period=5.0,
        actions=[GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(point_lio_dir, 'launch', 'point_lio_sim.launch.py')
                ),
                launch_arguments={
                    'point_lio_cfg_dir': point_lio_config,
                    'use_sim_time': use_sim_time,
                    'rviz': 'false',
                }.items()
            )
        ])]
    )

    # ========== 3. 静态 TF 发布 (map -> minimap) ==========
    static_tf_map_minimap = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_to_minimap',
        # 蓝方：28.7, 15, 0, 3.14, 0, 0
        # 红方：0.3, 0, 0, 0, 0, 0
        arguments=['28.7', '15', '0', '3.14', '0', '0', 'map', 'minimap'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    # ========== 4. 启动 Navigation2 (延迟8秒等待 Point-LIO 就绪) ==========
    navigation_launch = TimerAction(
        period=8.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(navi2_dir, 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'map': map_yaml,
                    'use_sim_time': use_sim_time,
                    'params_file': nav2_params,
                    'log_level': 'info',
                    'planner_container_name': 'livox_pointlio_container'
                }.items()
            )
        ]
    )

    # 启动仿真速度桥
    svb_node_launch = TimerAction(
        period=8.5,    # 等待gazebo和nav2启动
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(navi2_dir, 'launch', 'sim_velocity_bridge.launch.py')
                )
            )
        ]
    )

    # GICP 是 map -> camera_init 的唯一发布者，不同时启动 AMCL。
    cloud_filter = Node(
        package='msg_convert',
        executable='cloud_registered_crop_filter',
        name='cloud_registered_crop_filter',
        parameters=[os.path.join(msg_convert_dir, 'config', 'cloud_registered_crop_filter.yaml'),
                    {'use_sim_time': use_sim_time}],
        output='screen',
    )

    localization_launch = Node(
        package='icp_relocalization',
        executable='gicp_node',
        name='gicp_relocalization_node',
        parameters=[LaunchConfiguration('gicp_config'), {
            'use_sim_time': use_sim_time,
            'target_pcd_file': LaunchConfiguration('gicp_map'),
        }],
        output='screen',
    )

    # navigation_launch.py 不启动 map_server；单独管理它的生命周期。
    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        parameters=[nav2_params, {'use_sim_time': use_sim_time,
                                  'yaml_filename': map_yaml}],
        output='screen',
    )
    map_lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                     'node_names': ['map_server']}],
        output='screen',
    )

    # ========== 6. 启动 RViz (可选) ==========
    rviz_node = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config, '-f', LaunchConfiguration('rviz_fixed_frame')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    # ========== 组装 LaunchDescription ==========
    ld = LaunchDescription()

    # 添加参数声明
    ld.add_action(DeclareLaunchArgument(
        'gicp_config', default_value=os.path.join(gicp_dir, 'config', 'gicp_relocalization.yaml'),
        description='GICP parameters, including initial pose in the selected map'))
    ld.add_action(DeclareLaunchArgument(
        'gicp_map', default_value=os.path.join(gicp_dir, 'pcd', 'cloudlab_processed_blue.pcd'),
        description='PCD prior matching the Gazebo world and navigation map'))
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(DeclareLaunchArgument('rviz_config', default_value=os.path.join(navi2_dir, 'config', 'unified.rviz')))
    ld.add_action(DeclareLaunchArgument('rviz_fixed_frame', default_value='map'))
    ld.add_action(declare_point_lio_config_cmd)
    ld.add_action(declare_map_cmd)
    ld.add_action(declare_params_file_cmd)

    # 按顺序启动各模块
    ld.add_action(GroupAction(scoped=True, actions=[gazebo_sim_launch]))        # 1. Gazebo 仿真
    ld.add_action(point_lio_launch)          # 2. Point-LIO (延迟5s)
    ld.add_action(static_tf_map_minimap)     # 3. 静态 TF
    ld.add_action(navigation_launch)         # 4. Navigation2 (延迟8s)
    ld.add_action(svb_node_launch)
    ld.add_action(cloud_filter)
    ld.add_action(localization_launch)       # 5. GICP
    ld.add_action(map_server)
    ld.add_action(map_lifecycle)
    ld.add_action(rviz_node)                 # 6. RViz

    return ld
