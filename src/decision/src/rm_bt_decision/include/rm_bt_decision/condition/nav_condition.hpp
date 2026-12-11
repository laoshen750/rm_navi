/*
"enemy_outpost_destroyed"
"highland_fallback_active"
"highland_reached_once"
"outpost_safe_cooldown_active"
"fort_occupation_status"
"ammo_remaining"
"enemy_outpost_destroyed"
*/

#pragma once

#include "rm_bt_decision/blackboard.hpp"
#include "rm_bt_decision/ros_interface.hpp"
#include "rm_bt_decision/utils/area.hpp"
#include <behaviortree_cpp_v3/condition_node.h>
#include <behaviortree_cpp_v3/action_node.h>
#include <chrono>
#include <limits>

namespace rm_bt_decision {
class SetNavMode : public BT::SyncActionNode
{
public:
  SetNavMode(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};
class CheckRetreatCondition : public BT::ConditionNode
{
public:
  CheckRetreatCondition(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckGameTimeWindow : public BT::ConditionNode
{
public:
  CheckGameTimeWindow(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckBigEnergyActive : public BT::ConditionNode
{
public:
  CheckBigEnergyActive(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  bool energy_activated = false;
};

class CheckOutpostRemained : public BT::ConditionNode
{
public:
  CheckOutpostRemained(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class UpdateOutpostAttackState : public BT::ConditionNode
{
public:
  UpdateOutpostAttackState(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  enum class Phase
  {
    WAITING,
    AUTO_ATTACK,
    RETREAT,
    DONE
  };

  Phase phase_ = Phase::WAITING;
  int retreat_count_ = 0;
  int previous_game_status_ = 0;
  bool pregame_reset_done_ = false;
  std::chrono::steady_clock::time_point retreat_start_time_{};
};

class CheckOutpostAttackState : public BT::ConditionNode
{
public:
  CheckOutpostAttackState(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class SetEnemyOutpostDestroyed : public BT::ConditionNode
{
public:
  SetEnemyOutpostDestroyed(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class UpdateHighlandFallbackState : public BT::ConditionNode
{
public:
  UpdateHighlandFallbackState(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  int previous_game_status_ = 0;
};

class CheckHighlandFallbackActive : public BT::ConditionNode
{
public:
  CheckHighlandFallbackActive(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckOwnOutpostAlive : public BT::ConditionNode
{
public:
  CheckOwnOutpostAlive(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckOutpostSafeResponse : public BT::ConditionNode
{
public:
  CheckOutpostSafeResponse(const std::string & name, const BT::NodeConfiguration & config);

  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;

private:
  float last_health_ = std::numeric_limits<float>::max();
  std::chrono::steady_clock::time_point last_health_change_time_;
  bool cooldown_active_ = false;
  bool initialized_ = false;
};

class CheckAmmoLow : public BT::ConditionNode
{
public:
  CheckAmmoLow(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

class CheckOwnFortIdle : public BT::ConditionNode
{
public:
  CheckOwnFortIdle(const std::string & name, const BT::NodeConfiguration & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus tick() override;
};

}  // namespace rm_bt_decsion
