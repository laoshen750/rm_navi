#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory, get_package_share_path, get_package_prefix

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, GroupAction, TimerAction, SetEnvironmentVariable, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.conditions import LaunchConfigurationEquals
from launch.conditions import IfCondition

# Enum for world types
class WorldType:
    RMUC = 'RMUC'
    RMUL = 'RMUL'
    YOSEMITE = 'yosemite'


# Gazebo only finds its shader programs, system plugins and built-in models
# through GAZEBO_RESOURCE_PATH / GAZEBO_PLUGIN_PATH / GAZEBO_MODEL_PATH, which
# /usr/share/gazebo/setup.sh normally exports.  When that file is not sourced --
# or when the terminal inherited a broken value from a stale parent process --
# GAZEBO_RESOURCE_PATH is empty, gzserver logs "Unable to find shader lib" and
# gzclient then aborts on a null rendering::Camera, so the GUI comes up
# unresponsive with no robot drawn.  Resolve the system paths here instead of
# relying on the shell.
GAZEBO_SYSTEM_PATHS = {
    'GAZEBO_RESOURCE_PATH': ['/usr/share/gazebo-11'],
    'GAZEBO_PLUGIN_PATH': ['/usr/lib/x86_64-linux-gnu/gazebo-11/plugins'],
    'GAZEBO_MODEL_PATH': ['/usr/share/gazebo-11/models'],
}

"""
找到环境变量，按系统路径分割符切分。
空路径、不存在的路径、重复路径都会被丢弃。
把最终路径列表重新拼成字符串。
"""
def gazebo_system_path(name):
    """Return `name` with the Gazebo system defaults guaranteed to be present.

    Entries inherited from the environment are kept so user model directories
    keep working, but empty and non-existent ones are dropped: a corrupted
    entry is what makes the shader lookup fail in the first place.
    """
    entries = list(GAZEBO_SYSTEM_PATHS[name])
    for entry in os.environ.get(name, '').split(os.pathsep):
        if entry and entry not in entries and os.path.isdir(entry):
            entries.append(entry)
    return os.pathsep.join(entries)


def get_world_config(world_type):
    world_configs = {
        WorldType.RMUC: {
            # 相对于world，当前缩放模型此处平台高约 0.155 m；加上轮半径和落地余量。
            'x': '5.0',
            'y': '5.0',
            'z': '0.45',
            'yaw': '0.0',
            'world_path': 'RMUC2026_world/RMUC2026_world.world'
        },
        WorldType.RMUL: {
            'x': '4.3',
            'y': '3.35',
            'z': '1.16',
            'yaw': '0.0',
            'world_path': 'RMUL2024_world/RMUL2024_world.world'
            # 'world_path': 'RMUL2024_world/RMUL2024_world_dynamic_obstacles.world'
        },
         WorldType.YOSEMITE: {      # ← 新增
            'x': '0.0',
            'y': '0.0',
            'z': '0.0',
            'yaw': '0.0',
            'world_path': 'yosemite/yosemite.world'
        }
    }
    return world_configs.get(world_type, None)

def generate_launch_description():
    # Get the launch directory
    # 返回pb_rm_simulation这个包在安装空间share目录的绝对路径，现在返回的是当前根目录
    bringup_dir = get_package_share_directory('pb_rm_simulation')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # Specify xacro path
    default_robot_description = Command(['xacro ', os.path.join(
    get_package_share_directory('pb_rm_simulation'), 'urdf', 'simulation_waking_robot.xacro')])

    # Create the launch configuration variables
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('rviz')
    robot_description = LaunchConfiguration('robot_description')

    # Gazebo loads model plugins by searching GAZEBO_PLUGIN_PATH.  The Livox
    # sensor plugin is built into ros2_livox_simulation's lib directory; keep
    # the obstacle plugins in the search path as well.
    try:
        livox_plugin_dir = os.path.join(
            get_package_prefix('ros2_livox_simulation'), 'lib')
    except Exception:
        # Keep simulation launchable when the optional Livox package is not
        # installed; Gazebo will still load the robot and world plugins.
        livox_plugin_dir = ''
    obstacle_plugin_dir = os.path.join(
        get_package_share_directory('pb_rm_simulation'),
        'meshes', 'obstacles', 'obstacle_plugin', 'lib')
    # Set rather than append: appending would keep a corrupted inherited entry,
    # which is exactly what breaks the shader lookup.  gazebo_system_path()
    # already carries over the valid inherited directories.

    # 下面这几个环境变量会在launch进程中被gzclient自动使用来加载插件、寻找资源
    # 比如gzserver里看到model://就会从GAZEBO_MODEL_PATH每个目录下找模型
    append_enviroment = SetEnvironmentVariable(
        'GAZEBO_PLUGIN_PATH',
        os.pathsep.join(
            [gazebo_system_path('GAZEBO_PLUGIN_PATH')]
            + [p for p in (livox_plugin_dir, obstacle_plugin_dir) if p]))
    # World files use model://<world>/... URIs.  Add the package mesh root so
    # Gazebo can resolve RMUL/RMUC world meshes after installation.
    append_model_path = SetEnvironmentVariable(
        'GAZEBO_MODEL_PATH',
        os.pathsep.join([
            gazebo_system_path('GAZEBO_MODEL_PATH'),
            os.path.join(bringup_dir, 'meshes'),
        ]))
    # Also expose the package root for Gazebo resource and mesh URI lookup.
    append_resource_path = SetEnvironmentVariable(
        'GAZEBO_RESOURCE_PATH',
        os.pathsep.join([
            gazebo_system_path('GAZEBO_RESOURCE_PATH'),
            bringup_dir,
        ]))
    gazebo_log_path = SetEnvironmentVariable('GAZEBO_LOG_PATH', '/tmp/pb_rm_gazebo')
    gazebo_x11 = SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb')
    # Software rasterization cannot keep up with the world meshes plus the ray
    # sensor, which leaves gzclient unresponsive before the robot is drawn.
    # Render on the discrete GPU instead via PRIME offload.
    gazebo_prime_offload = SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1')
    gazebo_prime_vendor = SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='True',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value=WorldType.RMUC,
        description='Choose <RMUC> or <RMUL>'
    )

    declare_rviz_cmd = DeclareLaunchArgument('rviz', default_value='False', description='Legacy optional RViz viewer')

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        'rviz_config_file',
        default_value=os.path.join(bringup_dir, 'rviz', 'rviz2.rviz'),
        description='Full path to the RVIZ config file to use'
    )

    declare_robot_description_cmd = DeclareLaunchArgument(
        'robot_description',
        default_value=default_robot_description,
        description='Robot description'
    )

    # gzclient is started from the spawn_entity exit handler in the per-world
    # group below, once gzserver has finished loading the world.

    start_joint_state_publisher_cmd = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description
        }],
        output='screen'
    )

    start_robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description
        }],
        output='screen'
    )

    start_rviz_cmd = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        namespace='',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config_file')],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    def create_gazebo_launch_group(world_type):
        world_config = get_world_config(world_type)
        if world_config is None:
            return None

        # 改.world
        gazebo_server_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={
                'world': os.path.join(bringup_dir, 'world', world_config['world_path']),
                'verbose': 'true',
                'pause': 'false',
            }.items(),
        )

        spawn_robot = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-entity', 'robot',
                '-topic', 'robot_description',
                '-timeout', '60',
                '-x', world_config['x'],
                '-y', world_config['y'],
                '-z', world_config['z'],
                '-Y', world_config['yaw']
            ],
        )

        return GroupAction(
            condition=LaunchConfigurationEquals('world', world_type),
            actions=[
                gazebo_server_launch,
                # The factory service is available before Gazebo finishes loading
                # the world.  Waiting avoids a false spawn timeout during that phase.
                TimerAction(period=5.0, actions=[spawn_robot]),
                # gzclient must not connect while gzserver is still loading the
                # world: the RMUL/RMUC meshes take several seconds, and a client
                # that attaches during that window sits waiting for a scene that
                # does not arrive yet, which presents as an unresponsive window
                # with no robot drawn.  spawn_entity.py exits only once the
                # factory call returned, so the world is guaranteed to be up by
                # then -- start the GUI off that exit instead of a fixed delay.
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=spawn_robot,
                        on_exit=[
                            IncludeLaunchDescription(
                                PythonLaunchDescriptionSource(os.path.join(
                                    pkg_gazebo_ros, 'launch', 'gzclient.launch.py')),
                            )
                        ],
                    )
                ),
            ]
        )

    bringup_RMUC_cmd_group = create_gazebo_launch_group(WorldType.RMUC)
    bringup_RMUL_cmd_group = create_gazebo_launch_group(WorldType.RMUL)
    bringup_YOSEMITE_cmd_group = create_gazebo_launch_group(WorldType.YOSEMITE)
    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(append_enviroment)
    ld.add_action(append_model_path)
    ld.add_action(append_resource_path)
    ld.add_action(gazebo_log_path)
    ld.add_action(gazebo_x11)
    ld.add_action(gazebo_prime_offload)
    ld.add_action(gazebo_prime_vendor)

    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_robot_description_cmd)
    ld.add_action(start_joint_state_publisher_cmd)
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(bringup_RMUL_cmd_group) # type: ignore
    ld.add_action(bringup_RMUC_cmd_group) # type: ignore
    ld.add_action(bringup_YOSEMITE_cmd_group)
    # Gazebo client is the simulation GUI; RViz is controlled by rm_nav_bringup.
    ld.add_action(start_rviz_cmd)

    return ld
