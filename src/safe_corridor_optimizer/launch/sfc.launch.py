import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():

    # =========================================================
    # 获取当前package安装目录
    # 例如：
    # ~/your_ws/install/nav2_safe_corridor_optimizer/share/
    # nav2_safe_corridor_optimizer
    # =========================================================

    package_share = get_package_share_directory(
        "nav2_safe_corridor_optimizer"
    )

    # =========================================================
    # YAML配置
    # =========================================================

    config_file = os.path.join(
        package_share,
        "config",
        "safe_corridor.yaml"
    )

    # =========================================================
    # CasADi Python backend
    # 后面CMake会把scripts目录安装到share/package/scripts。
    # =========================================================

    casadi_script = os.path.join(
        package_share,
        "scripts",
        "casadi_backend.py"
    )

    # =========================================================
    # Safe Corridor node
    # =========================================================

    safe_corridor_node = Node(
        package="nav2_safe_corridor_optimizer",
        executable="safe_corridor_node",
        name="safe_corridor_optimizer",
        output="screen",

        parameters=[
            config_file,

            # 覆盖yaml中的空字符串。
            {
                "backend_casadi_script":
                    casadi_script
            },
        ],

        # 机器人地图话题不是/map，
        # 在这里改remapping。
        remappings=[
            ("map", "/map"),
        ],
    )

    return LaunchDescription([
        safe_corridor_node
    ])