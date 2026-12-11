/*
管理BT工厂、注册所有行为树节点类
加载XML树文件、提供tick执行接口
*/

#include "rm_bt_decision/bt_manager.hpp"
#include "rm_bt_decision/action/nav_action.hpp"
#include "rm_bt_decision/condition/get_game_status.hpp"
#include "rm_bt_decision/action/change_stance_action.hpp"
#include "rm_bt_decision/action/recovery_action.hpp"
#include "rm_bt_decision/action/resource_action.hpp"
#include "rm_bt_decision/action/send_goal.hpp"
#include "rm_bt_decision/condition/change_stance_condition.hpp"
#include "rm_bt_decision/condition/nav_condition.hpp"
#include "rm_bt_decision/condition/resource_condition.hpp"

#include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

namespace rm_bt_decision {
namespace {
inline void tickTreeExactlyOnce(BT::Tree & tree)
{
  // BehaviorTree.CPP v3 in this workspace does not expose Tree::tickExactlyOnce().
  // tickRoot() here is used as a compatible exact-once tick wrapper.
  tree.tickRoot();
}
}  // namespace

bool BTManager::initialize(
  std::shared_ptr<BT::Blackboard> blackboard, const std::string & tree_root_dir)
{
  tree_root_dir_ = tree_root_dir;
  registerNodes();
  return loadTrees(blackboard);
}

void BTManager::registerNodes()
{
  // Register only nodes with implementations in this package.
  factory_.registerNodeType<GetGameStatus>("GetGameStatus");
  factory_.registerNodeType<CheckRetreatCondition>("CheckRetreatCondition");
  factory_.registerNodeType<CheckGameTimeWindow>("CheckGameTimeWindow");
  factory_.registerNodeType<CheckBigEnergyActive>("CheckBigEnergyActive");
  factory_.registerNodeType<CheckOutpostSafeResponse>("CheckOutpostSafeResponse");
  factory_.registerNodeType<CheckOutpostRemained>("CheckOutpostRemained");
  factory_.registerNodeType<UpdateOutpostAttackState>("UpdateOutpostAttackState");
  factory_.registerNodeType<CheckOutpostAttackState>("CheckOutpostAttackState");
  factory_.registerNodeType<SetEnemyOutpostDestroyed>("SetEnemyOutpostDestroyed");
  factory_.registerNodeType<CheckHeroGuardActive>("CheckHeroGuardActive");
  factory_.registerNodeType<SetHeroGuardActive>("SetHeroGuardActive");
  factory_.registerNodeType<UpdateHighlandFallbackState>("UpdateHighlandFallbackState");
  factory_.registerNodeType<CheckHighlandFallbackActive>("CheckHighlandFallbackActive");
  factory_.registerNodeType<CheckOwnOutpostAlive>("CheckOwnOutpostAlive");
  factory_.registerNodeType<CheckAmmoLow>("CheckAmmoLow");
  factory_.registerNodeType<CheckOwnFortIdle>("CheckOwnFortIdle");

  factory_.registerNodeType<CheckCoinRemaining>("CheckCoinRemaining");
  factory_.registerNodeType<CheckEngagedSafeResponse>("CheckEngagedSafeResponse");
  factory_.registerNodeType<CheckRemoteExchangeCooldown>("CheckRemoteExchangeCooldown");
  factory_.registerNodeType<CheckRemainingAmmoExchange>("CheckRemainingAmmoExchange");
  factory_.registerNodeType<CheckNormalExchangeCooldown>("CheckNormalExchangeCooldown");
  factory_.registerNodeType<CheckInZone>("CheckInZone");
  factory_.registerNodeType<CheckCanFreeResurrect>("CheckCanFreeResurrect");
  factory_.registerNodeType<CheckEnergyActive>("CheckEnergyActive");
  factory_.registerNodeType<CheckCanActivateEnergy>("CheckCanActivateEnergy");
  factory_.registerNodeType<RequestReviveAction>("RequestReviveAction");
  factory_.registerNodeType<RequestRemoteAmmoExchangeAction>("RequestRemoteAmmoExchangeAction");
  factory_.registerNodeType<RequestRemoteHealthExchangeAction>("RequestRemoteHealthExchangeAction");
  factory_.registerNodeType<TunnelTimeoutBackoutAction>("TunnelTimeoutBackoutAction");

  factory_.registerNodeType<CheckHeat>("CheckHeat");
  factory_.registerNodeType<CheckOutpostTarget>("CheckOutpostTarget");
  factory_.registerNodeType<CheckOutpostLowHealthDefend>("CheckOutpostLowHealthDefend");
  factory_.registerNodeType<CheckEngagedStatus>("CheckEngagedStatus");
  factory_.registerNodeType<CheckHealth>("CheckHealth");
  factory_.registerNodeType<CheckEnemyAreaRecentlyHurt>("CheckEnemyAreaRecentlyHurt");
  factory_.registerNodeType<CheckTargetDistance>("CheckTargetDistance");
  factory_.registerNodeType<CheckCrossZoneTransition>("CheckCrossZoneTransition");
  factory_.registerNodeType<CheckCapacitorCapacity>("CheckCapacitorCapacity");
  factory_.registerNodeType<CheckStanceCooldown>("CheckStanceCooldown");
  factory_.registerNodeType<CheckStanceEffectLimit>("CheckStanceEffectLimit");
  factory_.registerNodeType<CheckManualStanceOverride>("CheckManualStanceOverride");
  factory_.registerNodeType<CheckShouldEnhanceStance>("CheckShouldEnhanceStance");
  factory_.registerNodeType<ApplyManualStanceOverride>("ApplyManualStanceOverride");
  factory_.registerNodeType<CheckStanceRefreshRequired>("CheckStanceRefreshRequired");
  factory_.registerNodeType<SetGyroState>("SetGyroState");
  factory_.registerNodeType<TunnelGyroAlignAction>("TunnelGyroAlignAction");
  factory_.registerNodeType<ChangeStance>("ChangeStance");
  factory_.registerNodeType<UpdateStanceDuration>("UpdateStanceDuration");
  factory_.registerNodeType<CheckTunnelDeformation>("CheckTunnelDeformation");
  factory_.registerNodeType<CheckInEnemyFortZone>("CheckInEnemyFortZone");
  factory_.registerNodeType<CheckEnemyDefenseHealthDrop>("CheckEnemyDefenseHealthDrop");
  factory_.registerNodeType<SetNavMode>("SetNavMode");
  factory_.registerNodeType<SendGoalAction>("SendGoal");
}

bool BTManager::loadTrees(const std::shared_ptr<BT::Blackboard> & blackboard)
{
  try {
    const std::string nav_tree_xml = tree_root_dir_ + "/tree/nav_tree.xml";
    const std::string stance_tree_xml = tree_root_dir_ + "/tree/stance_tree.xml";
    const std::string resource_tree_xml = tree_root_dir_ + "/tree/resource_tree.xml";

    for (const auto & path : {nav_tree_xml, stance_tree_xml, resource_tree_xml}) {
      if (!std::filesystem::exists(path) || std::filesystem::file_size(path) == 0) {
        throw std::runtime_error("Behavior tree XML is missing or empty: " + path);
      }
    }

    resource_tree_ = factory_.createTreeFromFile(resource_tree_xml, blackboard);
    nav_tree_ = factory_.createTreeFromFile(nav_tree_xml, blackboard);
    stance_tree_ = factory_.createTreeFromFile(stance_tree_xml, blackboard);
    
    main_tree_ = &nav_tree_;
  } catch (const std::exception & e) {
    std::cerr << "Error creating behavior tree: " << e.what() << std::endl;
    return false;
  }

  return true;
}

void BTManager::tickMainExactlyOnce()
{
  if (main_tree_ == nullptr) {
    return;
  }

  tickTreeExactlyOnce(*main_tree_);
}

void BTManager::tickStanceExactlyOnce()
{
  tickTreeExactlyOnce(stance_tree_);
}

void BTManager::run(double frequency_hz)
{
  if (frequency_hz <= 0.0) {
    frequency_hz = 10.0;
  }

  rclcpp::Rate loop_rate(frequency_hz);
  while (rclcpp::ok()) {
    // Tick order: resource (exchange/revive) -> tactical (mode) -> nav -> stance -> gimbal
    tickTreeExactlyOnce(resource_tree_);
    tickMainExactlyOnce();
    tickTreeExactlyOnce(stance_tree_);/////

    loop_rate.sleep();
  }
}

}  // namespace rm_bt_decision
