/*
更新进攻前哨状态，进攻返回SUCCESS
"enemy_outpost_destroyed" 对方前哨站是否存活（true为被摧毁）
"outpost_enhanced_defend_active" 本局前哨站撤退累积次数
"outpost_attack_active" 是否处于攻击前哨站状态

"game_status" 比赛阶段（0为未开始、1为第一局...)

本节点只更新状态，
*/
#pragma once

#include "rm_bt_decision/blackboard.hpp"
#include "rm_bt_decision/ros_interface.hpp"
#include <behaviortree_cpp_v3/condition_node.h>
#include <chrono>
#include <limits>

namespace rm_bt_decision{
class UpdateOutpostAttackState : public BT::ConditionNode{
  public:
  UpdateOutpostAttackState(const std::string &name, const BT::NodeConfiguration &config){}

  static BT::PortsList providedPorts() {
    return { 
      BT::OutputPort<int>("outpost_enhanced_defend_active"),
      BT::OutputPort<bool>("outpost_attack_active");
    };
  }

  BT::NodeStatus tick(){}

  private:
  rclcpp::Node::SharedPtr node_;
}

} // namespace rm_bt_decision
