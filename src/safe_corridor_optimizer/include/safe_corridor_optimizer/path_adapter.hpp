// 负责接受nav_msgs::Path数据，转换成vector<State>
// 连接前端planner与安全走廊节点

#pragma once

#include <vector>
#include "nav_msgs/msg/path.hpp"
#include "safe_corridor_optimizer/planner_core.hpp"

namespace safe_corridor_optimizer
{

class PathAdapter
{
public:
  /**
   * @brief 将 Nav2 Path 转换为 4WIS State 序列
   *
   * @param path Nav2 全局规划器输出路径
   * @param recompute_yaw
   *        true:
   *          根据相邻路径点重新计算 yaw。
   *
   *        false:
   *          优先使用 PoseStamped 中的 quaternion。
   */
  static std::vector<State> toStates(
    const nav_msgs::msg::Path & path,
    bool recompute_yaw = true);

  /**
   * @brief 将优化后的 State 序列转换回标准 Nav2 Path
   *
   * @param states 优化结果
   * @param reference_path 原始路径，只使用其 header 等信息
   */
  static nav_msgs::msg::Path toPath(
    const std::vector<State> & states,
    const nav_msgs::msg::Path & reference_path);

private:
  static geometry_msgs::msg::Quaternion yawToQuaternion(double yaw);

  static double quaternionToYaw(
    const geometry_msgs::msg::Quaternion & q);

  static bool quaternionValid(
    const geometry_msgs::msg::Quaternion & q);
};

}  // namespace safe_corridor_optimizer