/*
在三个目标点(通过端口传入）中选择巡逻姿态，时间超过阈值则换地
只有当基地血量下限、目标姿态不够三个时执行失败

"game_status"
"goal_pose"
*/

#pragma once

#include "behaviortree_cpp_v3/behavior_tree.h"
#include <random>
#include <string>
#include <vector>
#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "behaviortree_cpp_v3/behavior_tree.h"

#include "rm_bt_decision/blackboard.hpp"

namespace rm_bt_decision {

class RandomPatrolPose : public BT::SyncActionNode {
public:
  RandomPatrolPose(const std::string &name, const BT::NodeConfiguration &config);

  static BT::PortsList providedPorts();

  BT::NodeStatus tick() override;

private:
   std::mt19937 rng_{static_cast<unsigned>(
      std::chrono::steady_clock::now().time_since_epoch().count())};
   std::chrono::steady_clock::time_point last_switch_{};
   std::string cached_pose_;  // 缓存姿态
   int interval_sec_{8};   // 间隔秒数
   std::atomic<int32_t> own_base_hp_{2000}; 
   rclcpp::Node::SharedPtr node_;  // 需要手动管理节点指针
};

} // namespace rm_bt_decision 