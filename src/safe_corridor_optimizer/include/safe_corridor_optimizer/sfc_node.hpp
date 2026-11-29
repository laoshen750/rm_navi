// 安全走廊功能包的ros接口
/**
 * @brief Safe Corridor ROS2 Action Server
 * 1. 订阅 /map
 * 2. 保存 OccupancyGrid
 * 3. 接收 BT Navigator 发送的 OptimizePath Action
 * 4. 调用 4WIS SafeCorridorOptimizer
 * 5. 返回优化后的 nav_msgs::Path
 */

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "safe_corridor_optimizer/optimize_path_action.hpp"

#include "safe_corridor_optimizer/planner_core.hpp"
#include "safe_corridor_optimizer/sfc_optimizer.hpp"

namespace safe_corridor_optimizer
{

class SafeCorridorNode : public rclcpp::Node
{
public:
  using OptimizePath =
    safe_corridor_optimizer::action::OptimizePath;

  using GoalHandleOptimizePath =
    rclcpp_action::ServerGoalHandle<OptimizePath>;

  explicit SafeCorridorNode(
    const rclcpp::NodeOptions & options =
    rclcpp::NodeOptions());

private:
  /**
   * @brief 地图回调
   * /map:
   * nav_msgs/msg/OccupancyGrid
   *
   * 转换成 4WIS 自己的 OccupancyGrid。
   */
  void mapCallback(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const OptimizePath::Goal> goal);

  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleOptimizePath> goal_handle);

  /**
   * @brief Action goal 被接受
   * 这里不能直接运行 IPOPT，因为可能阻塞 ROS Executor。
   */
  void handleAccepted(
    const std::shared_ptr<GoalHandleOptimizePath> goal_handle);

  /**
   * @brief 真正执行 Safe Corridor + CasADi
   */
  void execute(
    const std::shared_ptr<GoalHandleOptimizePath> goal_handle);
  /**
   * @brief 声明ROS参数
   */
  void declareParameters();

  /**
   * @brief 从ROS参数生成4WIS PlannerConfig
   *
   * 虽然不再使用 Hybrid A*，
   * SafeCorridorOptimizer 仍使用其中：
   *
   * wheelbase
   * robot_length
   * robot_width
   * collision_clearance
   * max_steer
   * obstacle_threshold
   * unknown_is_obstacle
   *
   * 等参数。
   */
  PlannerConfig
  loadPlannerConfig() const;

  /**
   * @brief 加载 Safe Corridor / CasADi 配置
   */
  safe_corridor_optimizer::SafeCorridorConfig
  loadOptimizerConfig() const;

  rclcpp_action::Server<OptimizePath>::SharedPtr
    action_server_;

  rclcpp::Subscription<
    nav_msgs::msg::OccupancyGrid>::SharedPtr
    map_sub_;

  /**
   * @brief 调试用 publisher
   * Controller 不订阅它。而是走下面的路径
   * Action Result -> BT -> FollowPath -> MPPI
   * 这里只用于 RViz。
   */
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr
    optimized_path_pub_;

  /**
   * @brief 当前地图。
   * 使用 shared_ptr：
   * 每次优化开始时取得一份快照。
   */
  std::shared_ptr<OccupancyGrid>
    grid_;

  std::string map_frame_;

  /**
   * @brief 保护 grid_ 和 map_frame_
   *
   * 不会在整个优化期间锁住 mutex；
   * execute() 只在开始时复制 shared_ptr。
   */
  mutable std::mutex map_mutex_;

  /**
   * @brief 防止同时运行两个 IPOPT。
   */
  std::atomic_bool busy_{false};

  PlannerConfig planner_config_;

  SafeCorridorConfig optimizer_config_;
};

}  // namespace safe_corridor_optimizer