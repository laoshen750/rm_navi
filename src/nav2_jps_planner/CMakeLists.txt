cmake_minimum_required(VERSION 3.8)
project(nav2_jps_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

set(dependencies
  nav2_core
  nav2_costmap_2d
  nav2_util
  rclcpp
  rclcpp_lifecycle
  pluginlib
  tf2_ros
  tf2_geometry_msgs
  geometry_msgs
  nav_msgs
)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME} SHARED
  src/jps_planner_plugin.cpp
  src/jps_planner/graph_search.cpp
  src/jps_planner/jps_planner.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} Eigen3::Eigen Boost::boost)
ament_target_dependencies(${PROJECT_NAME} ${dependencies})

# 导出插件
pluginlib_export_plugin_description_file(nav2_core global_planner_plugin.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(${dependencies} Eigen3 Boost)

if(BUILD_TESTING)
  enable_testing()
  add_executable(planner_smoke test/planner_smoke.cpp)
  target_link_libraries(planner_smoke ${PROJECT_NAME})
  ament_target_dependencies(planner_smoke ${dependencies})
  add_test(NAME planner_smoke COMMAND planner_smoke)
endif()

ament_package()