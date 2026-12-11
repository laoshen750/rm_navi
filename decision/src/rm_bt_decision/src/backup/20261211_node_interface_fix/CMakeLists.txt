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
find_package(tf2_geometry_msgs REQUIRED)
find_package(ros_interfaces REQUIRED)

include_directories(include)
file(GLOB_RECURSE RM_BT_SOURCES CONFIGURE_DEPENDS src/*.cpp)
list(FILTER RM_BT_SOURCES EXCLUDE REGEX ".*/backup/.*")
add_executable(bt_decision ${RM_BT_SOURCES})
ament_target_dependencies(bt_decision
  rclcpp rclcpp_action ament_index_cpp behaviortree_cpp_v3
  geometry_msgs nav2_msgs tf2 tf2_geometry_msgs ros_interfaces)

install(TARGETS bt_decision DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY tree launch DESTINATION share/${PROJECT_NAME})
ament_package()
