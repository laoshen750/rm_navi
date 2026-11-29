import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    namespace = LaunchConfiguration("namespace")
    use_rviz = LaunchConfiguration("rviz")
    point_lio_cfg_dir = LaunchConfiguration("point_lio_cfg_dir")

    point_lio_dir = get_package_share_directory("point_lio")

    declare_namespace = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Namespace for the node",
    )

    declare_rviz = DeclareLaunchArgument(
        "rviz", default_value="True", description="Flag to launch RViz."
    )

    declare_point_lio_cfg_dir = DeclareLaunchArgument(
        "point_lio_cfg_dir",
        default_value=PathJoinSubstitution([point_lio_dir, "config", "mid360_sim.yaml"]),
        description="Path to the Point-LIO config file",
    )

    # 仿真传感器由 Gazebo 提供；容器只加载 Point-LIO，供 Nav2 加载规划器。
    start_point_lio_node = ComposableNodeContainer(
        package="rclcpp_components",
        executable="component_container_mt",
        name=LaunchConfiguration("container_name"),
        namespace=namespace,
        output="screen",
        composable_node_descriptions=[ComposableNode(
            package="point_lio",
            plugin="point_lio::LaserMappingNode",
            name="laserMapping",
            namespace=namespace,
            parameters=[point_lio_cfg_dir,
                        {"use_sim_time": LaunchConfiguration("use_sim_time")}],
            remappings=remappings,
            extra_arguments=[{"use_intra_process_comms": False}],
        )],
    )

    start_rviz_node = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        namespace=namespace,
        name="rviz",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        remappings=remappings,
        arguments=[
            "-d",
            LaunchConfiguration("rviz_config"),
        ],
    )

    start_static_tf2 = Node(
        package='tf2_ros',

        executable='static_transform_publisher',
        name='sim_body_to_robot_root',
        arguments=[
          '--x', '-0.12',
          '--y', '0.0',
          '--z', '-0.125',
          '--roll', '0.0',
          '--pitch', '0.0',
          '--yaw', '0.0',
          '--frame-id', 'body',
          '--child-frame-id', 'dummy',
        ],
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument("use_sim_time", default_value="true"))
    ld.add_action(DeclareLaunchArgument(
        "container_name", default_value="livox_pointlio_container"))
    ld.add_action(declare_namespace)
    ld.add_action(declare_rviz)
    ld.add_action(DeclareLaunchArgument(
        "rviz_config", default_value=PathJoinSubstitution([point_lio_dir, "rviz_cfg", "loam_livox.rviz"])))
    ld.add_action(declare_point_lio_cfg_dir)
    ld.add_action(start_point_lio_node)
    ld.add_action(start_rviz_node)
    ld.add_action(start_static_tf2)

    return ld
