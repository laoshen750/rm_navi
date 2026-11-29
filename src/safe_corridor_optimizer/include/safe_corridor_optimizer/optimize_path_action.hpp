#pragma once

/**
 * @brief Behavior Tree Action 节点作为BT navigator适配层
 * BT Blackboard {raw_path}
 *          ↓
 * OptimizePath ROS Action Goal
 *          ↓
 * safe_corridor_node
 *          ↓
 * ROS Action Result
 *          ↓
 * BT Blackboard {path}
 */

#include <string>
#include "nav_msgs/msg/path.hpp"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "safe_corridor_optimizer/optimize_path_action.hpp"
namespace safe_corridor_optimizer
{
class OptimizePathAction
  : public nav2_behavior_tree::BtActionNode<
      safe_corridor_optimizer::action::OptimizePath>
{
public:
  using Action =
    safe_corridor_optimizer::action::OptimizePath;

  OptimizePathAction(
    const std::string & xml_tag_name,
    const std::string & action_name,
    const BT::NodeConfiguration & conf);

  /**
   * @brief 声明BT XML可以使用的端口
   */
  static BT::PortsList providedPorts();

  /**
   * @brief BT开始执行时：
   */
  void on_tick() override;

  /**
   * @brief Action成功返回
   */
  BT::NodeStatus on_success() override;

  BT::NodeStatus on_aborted() override;

  /**
   * @brief Action取消
   */
  BT::NodeStatus on_cancelled() override;

  /**
   * @brief BT halt时重置输出
   */
  void halt() override;

private:
  /**
   * @brief 保存当前输入路径
   *
   * 如果优化失败，用于fallback。
   */
  nav_msgs::msg::Path input_path_;
};

}  // namespace safe_corridor_optimizer