#include "rm_bt_decision/condition/check_tunnel_deformation.hpp"
#include "rm_bt_decision/blackboard.hpp"
#include "rm_bt_decision/utils/nav_zone.hpp"
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace rm_bt_decision{
CheckTunnelDeformation::CheckTunnelDeformation(const std::string &name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config), last_tick_time_(std::chrono::steady_clock::now()){}

BT::PortsList CheckTunnelDeformation::providedPorts(){
  return{};
}

BT::NodeStatus CheckTunnelDeformation::tick(){
  auto blackboard = config().blackboard;
  
  // 读取数据
  const bool through_tunnel = blackboard->get<bool>("through_tunnel");
  const bool last_tunnel_prepare_active = blackboard ->get<bool>("tunnel_prepare_active");
  const bool current_in_tunnel = blackboard->get<bool>("current_in_tunnel");
  const bool in_transform_zone = blackboard->get<bool>("in_transform_zone");
  const bool tunnel_yaw_aligned = blackboard->get<bool>("tunnel_yaw_aligned");
  const long long time_accumulation = blackboard->get<long long>("time_accumulation");

  // 判断分支
  const bool tunnel_prepare_active =
    current_in_tunnel || (in_transform_zone && through_tunnel);
  if(tunnel_prepare_active){
    if(!last_tunnel_prepare_active){
        blackboard ->set("time_accumulation", 0);
        return BT::NodeStatus::SUCCESS;
    }

    auto now = std::chrono::steady_clock::now();
    auto elapsed = now - last_tick_time_;
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed);
    long long ms = elapsed_ms.count();
    long long gap = ms + time_accumulation;
    blackboard ->set("time_accumulation", gap);
    if(gap >= 15000){
        blackboard ->set("time_accumulation", 0);  // 重新开始计时
        blackboard ->set("tunnel_prepare_active", false);
        blackboard ->set("tunnel_yaw_aligned", false);
        last_tick_time_ = std::chrono::steady_clock::now();

        return BT::NodeStatus::FAILURE;
    }
  }

  blackboard->set("tunnel_prepare_active", tunnel_prepare_active);
  if (!tunnel_prepare_active) {
    blackboard->set("tunnel_yaw_aligned", false);
  }

  return BT::NodeStatus::SUCCESS;
}
} // namespace rm_bt_decision

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<rm_bt_decision::CheckTunnelDeformation>("CheckTunnelDeformation");
}
