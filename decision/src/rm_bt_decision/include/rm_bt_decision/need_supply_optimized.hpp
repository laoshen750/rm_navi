/*
ros_interface:剩余时间、当前血量、当前弹药量。
根据上述三个量判断是否进行补给
*/

#ifndef RM_SENTRY_DECISION__NEED_SUPPLY_OPTIMIZED_HPP_
#define RM_SENTRY_DECISION__NEED_SUPPLY_OPTIMIZED_HPP_

#include "behaviortree_cpp_v3/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "rm_bt_decision/ros_interface.hpp"
#include "rm_bt_decision/parameter_manager.hpp"

namespace rm_bt_decision {

class NeedSupplyOptimized : public BT::ConditionNode {
public:
    NeedSupplyOptimized(const std::string &name, const BT::NodeConfiguration &config);
    
    static BT::PortsList providedPorts() {
        return {
            BT::InputPort<int>("critical_time", 150, "关键剩余时间阈值 (s)"),
            BT::InputPort<int>("low_hp_threshold", 200, "低血量阈值"),
            BT::InputPort<int>("low_ammo_threshold", 200, "低弹量阈值")
        };
    }

    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node_;
    DataManager* data_manager_{nullptr};
    ParameterManager* param_manager_{nullptr};
    std::atomic<bool> suppressed_{false}; 
};

} // namespace rm_sentry_decision

#endif 