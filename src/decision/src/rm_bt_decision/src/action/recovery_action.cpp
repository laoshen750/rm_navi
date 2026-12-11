#include "rm_bt_decision/action/recovery_action.hpp"
#include "rm_bt_decision/utils/area.hpp"


#include <geometry_msgs/msg/twist.hpp>

#include <sstream>

namespace rm_bt_decision {

TunnelTimeoutBackoutAction::TunnelTimeoutBackoutAction(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::StatefulActionNode(name, config)
{
}

BT::PortsList TunnelTimeoutBackoutAction::providedPorts()
{
  return {
    BT::InputPort<double>("timeout_s", 6.0, "Time in tunnel before backout starts"),
    BT::InputPort<double>("max_backout_s", 12.0, "Maximum backout duration"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging"),
  };
}

BT::NodeStatus TunnelTimeoutBackoutAction::onStart()
{
  return onRunning();
}

BT::NodeStatus TunnelTimeoutBackoutAction::onRunning()
{
  const double timeout_s = getInput<double>("timeout_s").value_or(6.0);
  const double max_backout_s = getInput<double>("max_backout_s").value_or(12.0);

  const auto now = std::chrono::steady_clock::now();
  const auto current_pose = config().blackboard->get<geometry_msgs::msg::Pose>("current_pose");
  const int tunnel_idx = findTunnelIndexByPose(current_pose);

  // 不在任何隧道区域
  if (tunnel_idx < 0) {
    clearCmdVel();
    // 后退逃逸成功
    if (active_backout_) {
      return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::FAILURE;
  }

  // 之前不在隧道或者当前隧道索引和记录的索引不同
  if (!was_in_tunnel_ || tunnel_idx != active_tunnel_idx_) {
    clearCmdVel();
    was_in_tunnel_ = true;
    active_backout_ = false;
    active_tunnel_idx_ = tunnel_idx;
    entry_time_ = now;
    backout_start_time_ = {};      // 清空后退时间
    geometry_msgs::msg::Twist stopped;
    return BT::NodeStatus::FAILURE;
  }

  // 继续在隧道中停留
  const double duration = std::chrono::duration<double>(now - entry_time_).count();
  if (!active_backout_ && duration < timeout_s) {
    clearCmdVel();
    geometry_msgs::msg::Twist stopped;
    return BT::NodeStatus::FAILURE;
  }

  // 停留时间超过阈值，触发后退
  if (!active_backout_) {
    active_backout_ = true;
    backout_start_time_ = now;
  }

  // 后退时间超过阈值，停止后退
  const double backout_duration =
    std::chrono::duration<double>(now - backout_start_time_).count();
  if (backout_duration > max_backout_s) {
    clearCmdVel();
    geometry_msgs::msg::Twist stopped;
    return BT::NodeStatus::FAILURE;
  }

  // 计算后退速度
  const auto cmd_vel = computeBackoutVelocity(tunnel_idx);
  setTunnelEscapeCommand(true, cmd_vel);
  return BT::NodeStatus::RUNNING;
}

// 中断逻辑是直接把速度置零
void TunnelTimeoutBackoutAction::onHalted()
{
  const double timeout_s = getInput<double>("timeout_s").value_or(6.0);
  const int tunnel_idx = active_tunnel_idx_;
  clearCmdVel();
  geometry_msgs::msg::Twist stopped;
}

int TunnelTimeoutBackoutAction::findTunnelIndexByPose(
  const geometry_msgs::msg::Pose & pose) const
{
  const Point2D point{pose.position.x, pose.position.y, 0.0};
  for (std::size_t i = 0; i < tunnel_zone.size(); ++i) {
    if (tunnel_zone[i].contains(point)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

geometry_msgs::msg::Twist TunnelTimeoutBackoutAction::computeBackoutVelocity(const int tunnel_idx) const
{
  geometry_msgs::msg::Twist cmd_vel;
  const bool valid_tunnel_idx =
    tunnel_idx >= 0 && tunnel_idx < static_cast<int>(tunnel_recovery_configs.size());
  if (!valid_tunnel_idx) {
    return cmd_vel;
  }

  const auto & recovery_config = tunnel_recovery_configs[static_cast<std::size_t>(tunnel_idx)];
  cmd_vel.linear.x = recovery_config.recovery_vx_mps;
  cmd_vel.linear.y = recovery_config.recovery_vy_mps;
  cmd_vel.angular.z = 0.0;
  return cmd_vel;
}

// 设置逃逸状态和逃逸速度
void TunnelTimeoutBackoutAction::setTunnelEscapeCommand(
  const bool active,
  const geometry_msgs::msg::Twist & cmd_vel)
{
  config().blackboard->set("tunnel_escape_active", active);
  config().blackboard->set("tunnel_escape_cmd_vel", cmd_vel);
  config().blackboard->set("cmd_vel", cmd_vel);
}

void TunnelTimeoutBackoutAction::clearCmdVel()
{
  geometry_msgs::msg::Twist stopped;
  setTunnelEscapeCommand(false, stopped);
}

void TunnelTimeoutBackoutAction::resetState()
{
  was_in_tunnel_ = false;
  active_backout_ = false;
  active_tunnel_idx_ = -1;
  entry_time_ = {};
  backout_start_time_ = {};
}

}  // namespace rm_bt_decision