/*
初始化ROS2
创建blackboard、rosinterface、btmanager
启动循环（tick + spin）
*/
#include <behaviortree_cpp_v3/bt_factory.h>
#include <rclcpp/rclcpp.hpp>

#include "rm_bt_decision/bt_manager.hpp"


  int main(int argc, char* argv[]) {
      // 初始化 ROS2
      rclcpp::init(argc, argv);
      auto node = std::make_shared<rclcpp::Node>("bt_decision_node");
      RCLCPP_INFO(node->get_logger(), "行为树决策节点启动");

      // 创建黑板
      rm_bt_decision::Blackboard bb;
      bb.set("node", node);

      // 创建BTManager、完成行为树创建全逻辑
      rm_bt_decision::BTManager bt_manager;
      bt_manager.initialize(bb, "/home/shenyaotang/rm_navi/pb_rmsimulation/pb_rmsimulation/decision");
      bt_manager.run(30.0);

      RCLCPP_INFO(node->get_logger(), "节点注册完成");

      return 0;
  }

