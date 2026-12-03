/*
发送复活请求（免费与金币）
发送远程买弹请求
发送远程买血请求

"can_free_resurrect"
"coin_remaining"
"instant_resurrect_cost"
"remote_revive_request"
"revive_request"
"remote_ammo_exchange_count"
"remote_ammo_request"
"remote_health_exchange_count"
"remote_health_request"
*/

#pragma once

#include "rm_bt_decision/blackboard.hpp"
#include "rm_bt_decision/utils/log.hpp"
#include <behaviortree_cpp_v3/action_node.h>

namespace rm_bt_decision {
class RequestReviveAction : public BT::StatefulActionNode
{
public:
  RequestReviveAction(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  int instant_revive_count_{0};
};

class RequestRemoteAmmoExchangeAction : public BT::SyncActionNode
{
public:
  RequestRemoteAmmoExchangeAction(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class RequestRemoteHealthExchangeAction : public BT::SyncActionNode
{
public:
  RequestRemoteHealthExchangeAction(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};
}  // namespace rm_bt_decision