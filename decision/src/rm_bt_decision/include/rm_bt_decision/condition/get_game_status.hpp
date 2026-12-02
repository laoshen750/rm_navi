/*
"ammo_remaining" 剩余弹药量
"health" 剩余血量
"enemy_base_health" 敌方基地血量
"enemy_outpost_health" 敌方前哨站血量
"game_status"  比赛阶段
"game_time_remaining"  比赛剩余时间
"own_base_hp" 己方基地血量
"own_outpost_hp" 己方前哨站血量

该节点的作用是从行为树端口中读取要查选数据的key及其阈值（比如最小血量）；
根据key分情况写compare函数，key的值如果大于等于阈值则返回SUCCESS。
*/

#ifndef RM_BT_DECISION_GAME_STATUS
#define RM_BT_DECISION_GAME_STATUS

#include "behaviortree_cpp_v3/condition_node.h"
#include "rclcpp/rclcpp.hpp"

#include "rm_bt_interfaces/msg/game_status.hpp"
#include "rm_bt_interfaces/msg/robot_status.hpp"
#include "rm_bt_decision/utils/nav_zone.hpp"

#include <atomic>
#include <stdexcept>
#include <atomic>
#include <memory>

namespace rm_bt_decision {

class GetGameStatus : public BT::ConditionNode {
public:
  GetGameStatus(const std::string &name, const BT::NodeConfiguration &config);

  static BT::PortsList providedPorts() {
    return { 
      BT::InputPort<std::string>("token_key"),
      BT::InputPort<int>("threshold_value");
    };
  }

  BT::NodeStatus tick(){}

private:
  BT::NodeStatus ReadGameStatus(){}

  rclcpp::Node::SharedPtr node_;
};

} 