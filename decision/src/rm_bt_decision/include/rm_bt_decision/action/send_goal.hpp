/*
根据端口传入的信息判断是根据导航模式发布导航目标或根据传入的座标点发布导航目标

从端口读入位置(key)，直接导航到该位置。
这个节点需要考虑线程安全（tick线程与executor线程）：
导航到A目标的生命周期被打断，调用OnHalted异步设置取消导航。
下一次tick时（导航到B目标），取消导航的回调到达，节点会误以为目标B完成了。

目前的一个问题是response还没到时就被halted的情况下，无法取消目标。
*/

#pragma once


#include "behaviortree_cpp_v3/action_node.h"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <chrono>
#include <cmath>
#include <mutex>
#include <string>

#include "rm_bt_decision/blackboard.hpp"

namespace rm_bt_decision
{

class SendGoalAction : public BT::StatefulActionNode  // 使用v3的状态节点
{
public:

  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    SendGoalAction(const std::string& name, 
                  const BT::NodeConfiguration& config);  // 使用标准构造函数
    
    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<std::string>("mode"),
            BT::InputPort<double>("x", 2.0, "Target x in frame_id"),
            BT::InputPort<double>("y", 1.6, "Target y in frame_id"),
            BT::InputPort<double>("max_time_s", 30.0, "Max duration before FAILURE"),
            BT::InputPort<std::string>("frame_id", "map", "Target frame"),
            BT::InputPort<double>("max_abs_coord", 50.0, "Reject |x| or |y| beyond this"),
        };
    }

    BT::NodeStatus onStart() override;
    BT::NodeStatus onRunning() override;
    void onHalted() override;

private:
    void cancelCurrentGoal();
    rclcpp::Node::SharedPtr node_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
    std::string frame_id_ = "map";
    double target_x_;
    double target_y_;
    double max_time_s_;
    double max_abs_coord_;
    std::chrono::steady_clock::time_point start_time_;
    GoalHandleNav::SharedPtr goal_handle_;
    bool goal_accepted_ = false;
    bool goal_finished_ = false;
    rclcpp_action::ResultCode result_code_ = rclcpp_action::ResultCode::UNKNOWN;
    std::uint64_t generation_ = 0;

    std::mt19937 rng_{static_cast<unsigned>(
    std::chrono::steady_clock::now().time_since_epoch().count())};
    std::chrono::steady_clock::time_point last_switch_{};
    std::pair<double, double> cached_pose_{0.0, 0.0};  // 缓存姿态
    bool cached_pose_valid_{false};
    int interval_sec_{8};   // 间隔秒数
};

} // namespace rm_bt_decision
