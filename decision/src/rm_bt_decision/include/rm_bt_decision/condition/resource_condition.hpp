/*
resource树需要的condition节点

"coin_remaining"
"health"
"current_mode"
exit_key
exchange_count_key
"remaining_ammo_exchange"
"current_pose"
"can_activate_energy"
"big_energy_status"
"small_energy_status"
“instant_resurrect_cost”
"can_free_resurrect"
"remote_health_ruquest"
"remote_health_exchange_count"
"remote_ammo_request"
"remote_ammo_exchange_count
"receive_request"
*/

#pragma once

#include "rm_bt_decision/blackboard.hpp"
#include "rm_bt_decision/utils/area.hpp"
#include "rm_bt_decision/utils/log.hpp"
#include <behaviortree_cpp_v3/condition_node.h>
#include <chrono>
#include <limits>

namespace rm_bt_decision {
class CheckCoinRemaining : public BT::ConditionNode
{
public:
  CheckCoinRemaining(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckEngagedSafeResponse : public BT::ConditionNode
{
public:
  CheckEngagedSafeResponse(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  float last_health_ = std::numeric_limits<float>::max();
  std::chrono::steady_clock::time_point last_health_change_time_{};
  bool cooldown_active_ = false;
  bool initialized_ = false;
};

class CheckRemoteExchangeCooldown : public BT::ConditionNode
{
public:
  CheckRemoteExchangeCooldown(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  int last_exchange_count_ = 0;
  std::chrono::steady_clock::time_point last_exchange_time_{};
  bool initialized_ = false;
};

class CheckRemainingAmmoExchange : public BT::ConditionNode
{
public:
  CheckRemainingAmmoExchange(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckNormalExchangeCooldown : public BT::ConditionNode
{
public:
  CheckNormalExchangeCooldown(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  bool initialized_ = false;
  std::chrono::time_point<std::chrono::steady_clock> last_exchange_time_;
};

class CheckInZone : public BT::ConditionNode
{
public:
  CheckInZone(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckCanFreeResurrect : public BT::ConditionNode
{
public:
  CheckCanFreeResurrect(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckEnergyActive : public BT::ConditionNode
{
public:
  CheckEnergyActive(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckCanActivateEnergy : public BT::ConditionNode
{
public:
  CheckCanActivateEnergy(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

}  // namespace rm_bt_decision