cmake_minimum_required(VERSION 3.8)
project(ros_interfaces)

if(CMAKE_COMPILER_ID MATCHES "Clang|GNU")
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  add_compile_options(-Wall -Wextra -Wpedantic)
  set(CMAKE_BUILD_TYPE "Release")
  add_compile_options(-Werror)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

set(msg_files
  "msg/AllyRobotStatus.msg"
  "msg/Behavior.msg"
  "msg/DynamicObstacle.msg"
  "msg/DynamicObstacleArray.msg"
  "msg/EnemyRobotStatus.msg"
  "msg/GameInfo.msg"
  "msg/MpcPositionCommand.msg"
  "msg/PositionCommand.msg"
  "msg/RadarInfo.msg"
  "msg/SentryInfoOffline.msg"
  "msg/SentryInfoOnline.msg"
  "msg/TeamInformation.msg"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES std_msgs geometry_msgs nav_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
