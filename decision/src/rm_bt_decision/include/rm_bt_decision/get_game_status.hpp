/*
查询比赛状态、裁判系统数据：
敌方、己方基地血量与差值；
弹药量、血量；
前哨站剩余血量、是否被突破；
比赛剩余时间；
对方1-3号机器人（重装、步兵1、步兵2）剩余血量；
*/

#ifndef RM_BT_DECISION_GAME_STATUS
#define RM_BT_DECISION_GAME_STATUS

#include "behaviortree_cpp_v3/condition_node.h"
#include "rclcpp/rclcpp.hpp"

#include "rm_bt_interfaces/msg/game_status.hpp"
#include "rm_bt_interfaces/msg/robot_status.hpp"

#include <atomic>
#include <stdexcept>
#include <atomic>
#include <memory>

namespace rm_bt_decision {

enum token{
  std::chrono::steady_clock::current_time = 0;
  int self_base_hp;
  int enemy_base_hp;
  int current_ammo;
  int current_hp;
  int self_outpost_hp;
  int enemy_outpost_hp;
  int enemy1_hp;
  int enemy2_hp;
  int enemy3_hp;
  int enemy4_hp;
  int hero_hp;
}

class GetGameStatus : public BT::ConditionNode {
public:
  GetGameStatus(const std::string &name, const BT::NodeConfiguration &config);

  static BT::PortsList providedPorts() {
    return { BT::OutputPort<string>("status") };
  }


private:
  

  try{
    std::string status = getInput<std::string>("status")
  }catch(const std::invalid_argument){
    RCLCPP_WARN(this.get_logger(),"BT Node GetGameStatus failed : status is unassigned".c_str());
    return BT::NodeStatus::FAILURE;
  }

  rclcpp::Node::SharedPtr node_;
  token status;
};

} 