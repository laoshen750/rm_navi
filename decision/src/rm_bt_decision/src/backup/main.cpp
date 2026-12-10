/*
初始化ROS2
创建blackboard、rosinterface、btmanager
启动循环（tick + spin）
*/
#include <behaviortree_cpp_v3/bt_factory.h>
#include <rclcpp/rclcpp.hpp>

#include "rm_bt_decision/bt_manager.hpp"
#include "rm_bt_decision/ros_interface.hpp"
#include "rm_bt_decision/utils/tf_utils.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <thread>

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto blackboard = std::make_shared<rm_bt_decision::Blackboard>();
  auto bt_blackboard = blackboard->getBTBlackboard();
  auto ros_interface_node = std::make_shared<rm_bt_decision::ros_interface>(blackboard);
  auto transform_utils_node = std::make_shared<rm_bt_decision::TransformUtils>();
  const auto package_share_dir =
    ament_index_cpp::get_package_share_directory("rm_bt_decision");

  bt_blackboard->set<rclcpp::Node::SharedPtr>("node", ros_interface_node);
  bt_blackboard->set<std::shared_ptr<rm_bt_decision::TransformUtils>>(
    "transform_utils", transform_utils_node);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(ros_interface_node);
  executor.add_node(transform_utils_node);
  std::thread executor_thread([&executor]() { executor.spin(); });

  rm_bt_decision::BTManager bt_manager;
  if (!bt_manager.initialize(bt_blackboard, package_share_dir)) {
    RCLCPP_ERROR(ros_interface_node->get_logger(),
      "Failed to initialize behavior trees from: %s", package_share_dir.c_str());
    executor.cancel();
    executor_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  bt_manager.run(30.0);
  executor.cancel();
  executor_thread.join();
  rclcpp::shutdown();
  return 0;
}

