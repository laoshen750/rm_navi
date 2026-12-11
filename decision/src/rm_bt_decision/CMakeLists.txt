cmake_minimum_required(VERSION 3.8)
project(rm_bt_decision)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ros_interfaces REQUIRED)

include_directories(include)
# Explicit sources prevent archived/backup implementations from entering the target.
set(RM_BT_SOURCES
  src/main.cpp
  src/bt_manager.cpp
  src/ros_interface.cpp
  src/utils/tf_utils.cpp
  src/action/nav_action.cpp
  src/action/send_goal.cpp
  src/action/change_stance_action.cpp
  src/action/recovery_action.cpp
  src/action/resource_action.cpp
  src/condition/nav_condition.cpp
  src/condition/change_stance_condition.cpp
  src/condition/resource_condition.cpp
  src/condition/get_game_status.cpp
)
add_executable(bt_decision ${RM_BT_SOURCES})
ament_target_dependencies(bt_decision
  rclcpp rclcpp_action ament_index_cpp behaviortree_cpp_v3
  geometry_msgs nav2_msgs tf2 tf2_ros tf2_geometry_msgs std_msgs ros_interfaces)

install(TARGETS bt_decision DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY tree launch DESTINATION share/${PROJECT_NAME})
ament_package()
