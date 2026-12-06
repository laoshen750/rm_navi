#pragma once

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <memory>

#include "rm_bt_interfaces/msg/robot_status.hpp"
#include "rm_bt_interfaces/msg/game_status.hpp"

#include "rm_bt_decision/blackboard.hpp"
#include "rm_bt_decision/param_manager.hpp"
#include "rm_bt_decision/utils/tf_utils.hpp"

namespace rm_bt_decision {
class ros_interface : public rclcpp::Node
{
private:
  rclcpp::Subscription<ros_interfaces::msg::TeamInformation>::SharedPtr team_info_sub;
  rclcpp::Subscription<ros_interfaces::msg::GameInfo>::SharedPtr game_info_sub;

  rclcpp::Publisher<ros_interfaces::msg::Behavior>::SharedPtr behavior_pub;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr area_marker_timer_;
  std::shared_ptr<Blackboard> blackboard_;
  std::shared_ptr<ParamManager> param_manager_;
  bool area_markers_published_{false};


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

};
}  // namespace rm_bt_decision
