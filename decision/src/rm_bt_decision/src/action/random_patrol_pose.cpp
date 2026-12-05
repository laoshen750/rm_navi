#include "random_patrol_pose.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "rm_bt_decision/parameter_manager.hpp"
#include <chrono>

namespace rm_bt_decision {

RandomPatrolPose::RandomPatrolPose(const std::string &name, const BT::NodeConfiguration &config)
    : BT::SyncActionNode(name, config)
{}

BT::PortsList RandomPatrolPose::providedPorts() {
    return {
        BT::InputPort<std::string>("pose1"),
        BT::InputPort<std::string>("pose2"),
        BT::InputPort<std::string>("pose3"),
        BT::InputPort<int>("interval", 8, "切换间隔 (s)"),
        BT::OutputPort<std::string>("goal_pose")
    };
}

BT::NodeStatus RandomPatrolPose::tick() {
    int base_low = 1500;  // 硬编码基地低血量阈值
    auto blackboard = config().blackboard;
    int own_base_hp = blackboard ->get("own_base_hp");
    
    // 基地血量低于阈值需要保护基地
    if (own_base_hp < base_low) {
        return BT::NodeStatus::FAILURE;
    }

    // 从端口读取间隔时间
    if (interval_sec_ == 8) {
        int iv;
        if (getInput("interval", iv)) {
            interval_sec_ = iv;
        }
    }

    // 姿态数组
    std::vector<std::string> poses;
    std::string p1, p2, p3;
    if (getInput("pose1", p1) && !p1.empty()) poses.push_back(p1);
    if (getInput("pose2", p2) && !p2.empty()) poses.push_back(p2);
    if (getInput("pose3", p3) && !p3.empty()) poses.push_back(p3);
    if (poses.empty()) {
        RCLCPP_WARN(node_->get_logger(), "RandomPatrolPose: No poses provided, returning FAILURE");
        return BT::NodeStatus::FAILURE;
    }

    // 第一次巡逻或在某点巡逻时间达到阈值
    auto now = std::chrono::steady_clock::now();
    bool need_switch = cached_pose_.empty() ||
        std::chrono::duration_cast<std::chrono::seconds>(now - last_switch_).count() >= interval_sec_;
    if (need_switch) {
        // 创建一个均匀整数分布对象
        std::uniform_int_distribution<size_t> dist(0, poses.size()-1);
        cached_pose_ = poses[dist(rng_)];
        last_switch_ = now;
        // 返回 SUCCESS 让 ReactiveSequence 继续执行 SendGoalAction
        setOutput("goal_pose", cached_pose_);
        return BT::NodeStatus::SUCCESS;  // 修复：返回SUCCESS而不是FAILURE
    }

    setOutput("goal_pose", cached_pose_);
    return BT::NodeStatus::SUCCESS;  // 改为 SUCCESS，只有在没有有效pose时才返回FAILURE
}

} // namespace rm_sentry_decision

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<rm_bt_decision::RandomPatrolPose>("RandomPatrolPose");
} 
