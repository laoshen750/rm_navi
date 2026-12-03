#include "rm_bt_decision/condition/update_outpost_attack_state.hpp"
#include "rm_bt_decision/blackboard.hpp"
#include "rm_bt_decision/utils/nav_zone.hpp"
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace rm_bt_decision{
UpdateOutpostAttackState::Up(const std::string &name,
                             const BT::NodeConfiguration &config)
    : BT::ConditionNode(name, config) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  node_ = rclcpp::Node::make_shared("get_game_status_bt_node");
}

BT::NodeStatus UpdateOutpostAttackState::tick(){
  // 读取黑板中的数据
  try{
    int game_stage = config().blackboard.get("game_status");
    bool is_attack_active = config().blackboard.get("outpost_attack_active");
    bool is_outpost_destroyed = config().blackboard.get("enemy_outpost_destroyed");
    int defend_active = config().blackboard.get("outpost_enhanced_defend_active");
  }catch(const std::exception e){
    RCLCPP_WARN(node_.get_logger(), );
  }

  // 判断状态
  if(!is_attack_active){
    return BT::NodeStatus::FAILURE;
  }
  if((game_stage != 0) || !is_outpost_destroyed) {
    config().set<bool>("outpost_attack_active", false);
    return BT::NodeStatus::FAILURE;
  }

  // 比赛开始、前哨存活且保持进攻状态则返回SUCCESS
  return BT::NodeStatus::SUCCESS;
}
} // namespace rm_bt_decision

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<rm_bt_decision::UpdateOutpostAttackState>("UpdateOutpostAttackState");
} 