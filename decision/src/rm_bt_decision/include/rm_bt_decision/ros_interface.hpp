#pragma once

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <array>
#include <memory>
#include <mutex>

#include "rm_bt_interfaces/msg/robot_status.hpp"
#include "rm_bt_interfaces/msg/game_status.hpp"

#include "rm_bt_decision/blackboard.hpp"
#include "rm_bt_decision/param_manager.hpp"

namespace rm_bt_decision {
class ros_interface : public rclcpp::Node
{
private:
  rclcpp::Subscription<ros_interfaces::msg::TeamInformation>::SharedPtr team_info_sub;
  rclcpp::Subscription<ros_interfaces::msg::GameInfo>::SharedPtr game_info_sub;

  rclcpp::Publisher<ros_interfaces::msg::Behavior>::SharedPtr behavior_pub;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
  rclcpp::Subscription<ros_interfaces::msg::MpcPositionCommand>::SharedPtr mpc_cmd_sub;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr area_marker_timer_;
  mutable std::mutex mpc_msg_mutex_;
  ros_interfaces::msg::MpcPositionCommand::SharedPtr last_mpc_msg_;
  bool has_last_mpc_msg_{false};
  rclcpp::TimerBase::SharedPtr tunnel_check_timer_;
  std::shared_ptr<Blackboard> blackboard_;
  std::shared_ptr<ParamManager> param_manager_;
  bool area_markers_published_{false};

  geometry_msgs::msg::Pose current_pose_;
  mutable std::mutex current_pose_mutex_;
  bool tunnel_detect_latched_{false};
  int active_tunnel_idx_{-1};
  bool active_tunnel_entered_{false};

  // 回调函数声明
  void teamInfoCallback(const ros_interfaces::msg::TeamInformation::SharedPtr msg);
  void gameInfoCallback(const ros_interfaces::msg::GameInfo::SharedPtr msg);
  void radarInfoCallback(const ros_interfaces::msg::RadarInfo::SharedPtr msg);
  void sentryOfflineCallback(const ros_interfaces::msg::SentryInfoOffline::SharedPtr msg);
  void sentryOnlineCallback(const ros_interfaces::msg::SentryInfoOnline::SharedPtr msg);

public:
  ros_interface(std::shared_ptr<Blackboard> & blackboard_ptr);
  ~ros_interface() override = default;

  std::shared_ptr<ParamManager> getParamManager() const { return param_manager_; }

  bool isTroughZone(const ros_interfaces::msg::MpcPositionCommand::SharedPtr msg, const Area_Square & zone);
  bool isTroughTunnel(const ros_interfaces::msg::MpcPositionCommand::SharedPtr msg,
    const std::array<Area_Square, 4> & tunnel_areas);
};
}  // namespace rm_bt_decision