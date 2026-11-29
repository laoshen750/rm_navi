cmake_minimum_required(VERSION 3.8)

project(safe_corridor_optimizer)

# ============================================================
# Compiler
# ============================================================

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
  )
endif()


# ============================================================
# Dependencies
# ============================================================

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

find_package(nav2_behavior_tree REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)

find_package(rosidl_default_generators REQUIRED)

# 4WIS planner_core / optimizer使用Eigen。
find_package(Eigen3 REQUIRED)


# ============================================================
# Generate OptimizePath.action
# 这部分负责用rosidl把action文件解释成DDS通用的形式
# ============================================================

rosidl_generate_interfaces(
  ${PROJECT_NAME}

  "action/OptimizePath.action"

  DEPENDENCIES
    nav_msgs
)


# ============================================================
# ros2接口包编译后会产生一堆库，包括cpp c等等
# 这个函数就是用来获取某个接口包生成的、特定类型支持（typesupport）的CMake目标名
# 在同一包中使用自己的消息
# ============================================================
rosidl_get_typesupport_target(
  cpp_typesupport_target
  ${PROJECT_NAME}
  "rosidl_typesupport_cpp"
)


# ============================================================
# Algorithm library
#
# 把4WIS算法层做成一个内部library。
# safe_corridor_node只需要link这个library，
# 不需要把算法cpp重复编译进去。
# ============================================================

add_library(
  safe_corridor_core

  src/planner_core.cpp
  src/sfc_optimizer.cpp
  src/path_adapter.cpp  # 注意这个文件也是算法层
)

# 给目标设置头文件搜索路径，分构建时和安装后
target_include_directories(
  safe_corridor_core
  PUBLIC

  $<BUILD_INTERFACE:
    ${CMAKE_CURRENT_SOURCE_DIR}/include>

  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
  safe_corridor_core

  nav_msgs
  geometry_msgs
)

# 目标依赖的动态库
target_link_libraries(
  safe_corridor_core
  Eigen3::Eigen
)

# ============================================================
# ROS Action Server node包装节点
# ============================================================

add_executable(
  safe_corridor_node

  src/safe_corridor_node.cpp
  src/safe_corridor_node_main.cpp
)

target_include_directories(
  safe_corridor_node
  PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(
  safe_corridor_node

  rclcpp
  rclcpp_action

  nav_msgs
  geometry_msgs
  std_msgs
)

target_link_libraries(
  safe_corridor_node

  safe_corridor_core

  # 同package Action typesupport
  "${cpp_typesupport_target}"
)


# ============================================================
# Nav2 Behavior Tree plugin
# 这里是SHARED library，
# 包装BT所用的插件
# bt_navigator会通过plugin_lib_names加载.so。
# ============================================================

add_library(
  safe_corridor_bt_node
  SHARED

  src/optimize_path_action.cpp
)

target_include_directories(
  safe_corridor_bt_node
  PRIVATE

  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(
  safe_corridor_bt_node

  rclcpp
  rclcpp_action

  nav_msgs

  nav2_behavior_tree
  behaviortree_cpp_v3
)

target_link_libraries(
  safe_corridor_bt_node

  "${cpp_typesupport_target}"
)

# Nav2 BT plugins需要这个definition。
target_compile_definitions(
  safe_corridor_bt_node
  PRIVATE
  BT_PLUGIN_EXPORT
)

# ============================================================
# Install headers
# ============================================================

install(
  DIRECTORY    # 将include目录里的内容复制到destination
    include/

  DESTINATION
    include    # 全局的include
)

# ============================================================
# Install core library + BT shared library
# ============================================================

install(
  TARGETS

    safe_corridor_core
    safe_corridor_bt_node

  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# ============================================================
# Install executable：
# ros2 run nav2_safe_corridor_optimizer safe_corridor_node
# ============================================================

install(
  TARGETS
    safe_corridor_node

  DESTINATION
    lib/${PROJECT_NAME}
)

# ============================================================
# Install py
# ============================================================

install(
  PROGRAMS

  scripts/casadi_backend.py

  DESTINATION
    share/${PROJECT_NAME}/scripts
)


# ============================================================
# Install config / BT XML / launch
# ============================================================

install(
  DIRECTORY

    config
    behavior_trees
    launch

  DESTINATION
    share/${PROJECT_NAME}
)


# ============================================================
# Export dependencies
# ============================================================

ament_export_include_directories(
  include
)

ament_export_dependencies(
  rosidl_default_runtime
)

# ============================================================
# Package
# ============================================================

ament_package()