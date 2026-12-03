#include "rm_bt_decision/action/resource_action.hpp"
#include "rm_bt_decision/utils/log.hpp"

#include <cstdint>

namespace rm_bt_decision {
// -----------  请求免费复活或金币即时复活  ----------
RequestReviveAction::RequestReviveAction(const std::string & name, const BT::NodeConfiguration & config)
: BT::StatefulActionNode(name, config)  // 注意这里基类变了
{
}

BT::PortsList RequestReviveAction::providedPorts()
{
  return {BT::InputPort<std::string>("revive_type", "free", "free or instant"),
    BT::InputPort<int>("max_instant_revive_count", 1, "Max instant revive request count")};
}

BT::NodeStatus RequestReviveAction::onStart()
{
  auto blackboard = config().blackboard;
  const std::string revive_type = getInput<std::string>("revive_type").value_or("free");
  if (revive_type == "free") {
    if (!blackboard->get<bool>("can_free_resurrect")) {
      return BT::NodeStatus::FAILURE;
    }
    blackboard->set<uint8_t>("revive_request", 1);
    detail::logTransition(detail::TreeKind::RESOURCE, "RequestReviveAction", true, "revive_type=free");
  } else if (revive_type == "instant") {
    const int max_instant_revive_count = getInput<int>("max_instant_revive_count").value_or(1);
    if (instant_revive_count_ >= max_instant_revive_count) {
      return BT::NodeStatus::FAILURE;
    }
    const int cost = blackboard->get<int>("instant_resurrect_cost");
    const int coin = blackboard->get<int>("coin_remaining");
    if (coin < cost) {
      return BT::NodeStatus::FAILURE;
    }
    blackboard->set<uint8_t>("remote_revive_request", 1);
    ++instant_revive_count_;
  } else {
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

// 第二帧：立即复位为 0，并报告成功
BT::NodeStatus RequestReviveAction::onRunning()
{
  auto blackboard = config().blackboard;

  blackboard->set<uint8_t>("revive_request", 0);
  blackboard->set<uint8_t>("remote_revive_request", 0);

  return BT::NodeStatus::SUCCESS;
}

void RequestReviveAction::onHalted()
{
  auto blackboard = config().blackboard;
  blackboard->set<uint8_t>("revive_request", 0);
  blackboard->set<uint8_t>("remote_revive_request", 0);
}

// -------------- 根据已经成功兑换弹药次数生成下一次远程买弹的请求编号 ----------------
RequestRemoteAmmoExchangeAction::RequestRemoteAmmoExchangeAction(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList RequestRemoteAmmoExchangeAction::providedPorts()
{
  return {};
}

BT::NodeStatus RequestRemoteAmmoExchangeAction::tick()
{
  auto blackboard = config().blackboard;
  const int success_count = blackboard->get<int>("remote_ammo_exchange_count");
  const auto request_num = static_cast<uint8_t>(success_count + 1);
  blackboard->set<uint8_t>("remote_ammo_request", request_num);
  
  return BT::NodeStatus::SUCCESS;
}

// ----------  根据已经成功兑换血量的次数生成下一次远程买血请求编号  ----------

RequestRemoteHealthExchangeAction::RequestRemoteHealthExchangeAction(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList RequestRemoteHealthExchangeAction::providedPorts()
{
  return {};
}

BT::NodeStatus RequestRemoteHealthExchangeAction::tick()
{
  auto blackboard = config().blackboard;
  const int success_count = blackboard->get<int>("remote_health_exchange_count");
  const auto request_num = static_cast<uint8_t>(success_count + 1);
  blackboard->set<uint8_t>("remote_health_request", request_num);

  return BT::NodeStatus::SUCCESS;
}
}  // namespace rm_bt_decision