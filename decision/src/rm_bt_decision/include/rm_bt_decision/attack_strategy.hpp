// 基地攻击策略:接受血量、机器人状态两个信息（hp_sub_、status_sub_)
/*
三个原子变量：enemy_base_hp、our_base_hp、is_blue_
*/

#ifndef RM_SENTRY_DECISION__ATTACK_STRATEGY_HPP_
#define RM_SENTRY_DECISION__ATTACK_STRATEGY_HPP_

#include "behaviortree_cpp_v3/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "rm_bt_interfaces/msg/all_robot_hp.hpp"
#include "rm_bt_interfaces/msg/robot_status.hpp"
#include <atomic>

namespace rm_bt_decision {

class AttackStrategy : public BT::ConditionNode {
public:
  AttackStrategy(const std::string &name, const BT::NodeConfiguration &config);

  static BT::PortsList providedPorts() {
    return { BT::OutputPort<bool>("attack_enemy_base") };
  }

  BT::NodeStatus tick() override;

private:
  std::atomic<int32_t> enemy_base_hp_{0};
  std::atomic<int32_t> our_base_hp_{0};
  std::atomic<bool> is_blue_{false};

  rclcpp::Subscription<rm_bt_interfaces::msg::GameStatus>::SharedPtr hp_sub_;
  rclcpp::Subscription<rm_bt_interfaces::msg::RobotStatus>::SharedPtr status_sub_;
  rclcpp::Node::SharedPtr node_;
};

} // namespace rm_bt_decision

#endif // RM_SENTRY_DECISION__ATTACK_STRATEGY_HPP_ 