/*
本节点作用是检查机器人是否处于过洞、准备过洞状态
*/
#pragma once

#include "rm_bt_decision/blackboard.hpp"
#include "rm_bt_decision/ros_interface.hpp"
#include <behaviortree_cpp_v3/condition_node.h>
#include <chrono>
#include <limits>

namespace rm_bt_decision{
  class CheckTunnelDeformation : public BT::ConditionNode{
    public:
    CheckTunnelDeformation(const std::string &name, const BT::NodeConfiguration &config);
    static BT::PortsList providedPorts();
    BT::NodeStatus tick() override;

    private:
    float last_health_ = 100.0f;
    bool health_initialized_ = false;
    std::chrono::steady_clock::time_point last_tick_time_ ;
    };

} // namespace rm_bt_decision
