/*
ros_interface：当前弹药量、剩余血量
*/

#ifndef RM_SENTRY_DECISION__ROBOT_STATUS_SUB_OPTIMIZED_HPP_
#define RM_SENTRY_DECISION__ROBOT_STATUS_SUB_OPTIMIZED_HPP_

#include "behaviortree_cpp_v3/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "rm_bt_decision/ros_interface.hpp"
#include "rm_bt_decision/parameter_manager.hpp"
#include <memory>

namespace rm_bt_decision {

class RobotStatusSubOptimized : public BT::ConditionNode {
public:
    RobotStatusSubOptimized(const std::string& name, 
                           const BT::NodeConfiguration& config);
    
    static BT::PortsList providedPorts() {
        return {
            BT::InputPort<int>("min_hp"),
            BT::InputPort<int>("min_bullets"),  // 最小弹药量
            BT::OutputPort<bool>("is_status_ok")
        };
    }

    BT::NodeStatus tick() override;

private:
    rclcpp::Node::SharedPtr node_;
    DataManager* data_manager_{nullptr};
    std::shared_ptr<ParameterManager> param_manager_;
};

} // namespace rm_bt_decision

#endif 