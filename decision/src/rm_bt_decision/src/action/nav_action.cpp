#include "rm_bt_decision/action/nav_action.hpp"
#include "rm_bt_decision/utils/log.hpp"
#include "rm_bt_decision/utils/area.hpp"
#include <cmath>
#include <iostream>
#include <sstream>

namespace rm_bt_decision {
SetNavMode::SetNavMode(const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config) {}
BT::PortsList SetNavMode::providedPorts()
{
  return {BT::InputPort<std::string>("mode")};
}
BT::NodeStatus SetNavMode::tick()
{
  const auto mode = getInput<std::string>("mode");
  if (!mode) return BT::NodeStatus::FAILURE;
  const std::unordered_map<std::string, Sentry_BT::NavMode> modes{
    {"PATROL", Sentry_BT::PATROL}, {"TRACING", Sentry_BT::TRACING},
    {"RETREAT", Sentry_BT::RETREAT}, {"RESPONSE", Sentry_BT::RESPONSE},
    {"MANUAL", Sentry_BT::MANUAL}};
  const auto it = modes.find(mode.value());
  if (it == modes.end()) return BT::NodeStatus::FAILURE;
  config().blackboard->set<Sentry_BT::NavMode>("current_mode", it->second);
  return BT::NodeStatus::SUCCESS;
}

// ------------------- CheckTargetLocked -------------------
CheckTargetLocked::CheckTargetLocked(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckTargetLocked::providedPorts()
{
  return {
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging"),
  };
}

BT::NodeStatus CheckTargetLocked::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");

  static int tick_count = 0;
  static std::chrono::time_point<std::chrono::system_clock> last_seen_time =
    std::chrono::system_clock::now();

  const auto current_pose = blackboard->get<geometry_msgs::msg::Pose>("current_pose");
  const Point2D robot_point{current_pose.position.x, current_pose.position.y, 0.0};

  bool target_valid = blackboard->get<bool>("target_valid");
  target_pose = blackboard->get<geometry_msgs::msg::Pose>("target_pose");

  const Point2D target_point{target_pose.position.x, target_pose.position.y, 0.0};
  const auto tactical_mode = blackboard->get<TacticalMode>("tactical_mode");
  const auto armor_id = blackboard->get<int>("target_armor_id");
  const auto & include_areas = tracking_areas.at(tactical_mode);

  bool in_attack_area = false;
  int target_area_index = -1;
  for (std::size_t i = 0; i < include_areas.size(); ++i) {
    if (include_areas[i].contains(target_point) && include_areas[i].contains(robot_point)) {
      target_area_index = static_cast<int>(i);
      in_attack_area = true;
      break;
    }
  }
  bool condition_met = false;
  const bool target_in_engineering =
    target_valid && engineering_zone.contains(target_point) && armor_id == 3;
  const bool target_in_supply = target_valid && enemy_supply_zone.contains(target_point);
  blackboard->set("not_aim_enemy", target_in_engineering || target_in_supply);
  // std::cout << "armor_id:" << armor_id << ",target_in_engineering:" << target_in_engineering <<
  // "target_point:(" << target_point.x << "," << target_point.y << ")" << "target_valid =" << target_valid
  // << "target_in_supply =" << target_in_supply << std::endl;
  if (!target_in_engineering && !target_in_supply) {
    if (in_attack_area && target_valid) {
      last_seen_time = std::chrono::system_clock::now();
      // blackboard->set<NavMode>("current_mode", NavMode::TRACING);
      condition_met = true;
      tick_count = 0;
    } else if (in_attack_area) {
      auto now = std::chrono::system_clock::now();
      double lost_duration = std::chrono::duration<double>(now - last_seen_time).count();

      // 容忍 1.0 秒内的视觉丢失
      if (lost_duration < 1.0) {
        tick_count++;
        // blackboard->set<NavMode>("current_mode", NavMode::TRACING);
        condition_met = true;
      } else {
        tick_count = 0;
      }
    } else {
      tick_count = 0;
    }
  }

  std::ostringstream lock_detail;
  lock_detail << "target_valid=" << target_valid << ", in_attack_area=" << in_attack_area << ", target_xy=("
              << target_pose.position.x << ", " << target_pose.position.y << ")"
              << ", tactical_mode=" << static_cast<int>(tactical_mode);
  detail::logTransition(
    detail::TreeKind::NAV, "CheckTargetLocked", condition_met, lock_detail.str(), branch);
  return condition_met ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- CheckTargetArmorId -------------------
CheckTargetArmorId::CheckTargetArmorId(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckTargetArmorId::providedPorts()
{
  return {BT::InputPort<int>("target_id", "Expected target armor ID"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckTargetArmorId::tick()
{
  const auto blackboard = config().blackboard;
  const int expected_id = getInput<int>("target_id").value_or(-1);
  const std::string branch = getInput<std::string>("branch").value_or("");
  const bool target_valid = blackboard->get<bool>("target_valid");
  const int target_id = blackboard->get<int>("target_armor_id");
  const bool matched = target_valid && target_id == expected_id;

  std::ostringstream oss;
  oss << "target_valid=" << target_valid << ", target_id=" << target_id
      << ", expected_id=" << expected_id;
  detail::logTransition(detail::TreeKind::STANCE, "CheckTargetArmorId", matched, oss.str(), branch);

  return matched ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- CheckHeroGuardActive -------------------
CheckHeroGuardActive::CheckHeroGuardActive(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckHeroGuardActive::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckHeroGuardActive::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const bool active = blackboard->get<bool>("hero_guard_active");

  detail::logTransition(detail::TreeKind::NAV,
    "CheckHeroGuardActive",
    active,
    active ? "hero guard enabled" : "hero guard disabled",
    branch);
  if (active) {
    blackboard->set<NavMode>("current_mode", NavMode::RESPONSE);
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// ------------------- SetHeroGuardActive -------------------
SetHeroGuardActive::SetHeroGuardActive(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList SetHeroGuardActive::providedPorts()
{
  return {BT::InputPort<bool>("active", "Target hero guard state"),
    BT::InputPort<bool>(
      "exit_nav_mode", false, "Set patrol mode when disabling hero guard"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus SetHeroGuardActive::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const auto target_active = getInput<bool>("active");
  if (!target_active) {
    throw BT::RuntimeError("missing required input [active]: ", target_active.error());
  }

  const bool exit_nav_mode = getInput<bool>("exit_nav_mode").value_or(false);
  const bool active = blackboard->get<bool>("hero_guard_active");
  const bool changed = active != target_active.value();
  if (changed) {
    blackboard->set<bool>("hero_guard_active", target_active.value());
    if (!target_active.value() && exit_nav_mode) {
      blackboard->set<NavMode>("current_mode", NavMode::PATROL);
    }
  }
  std::ostringstream oss;
  oss << "hero_guard_active " << active << " -> " << target_active.value()
      << (changed ? " (changed)" : " (unchanged)");
  detail::logTransition(
    detail::TreeKind::NAV, "SetHeroGuardActive", target_active.value(), oss.str(), branch);
  return BT::NodeStatus::SUCCESS;
}

// ------------------- CheckManualOverride -------------------
CheckManualOverride::CheckManualOverride(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckManualOverride::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckManualOverride::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");

  const auto current_control_mode = blackboard->get<ControlMode>("control_mode");
  if (current_control_mode != ControlMode::MANUAL_CONTROL) {
    detail::logTransition(
      detail::TreeKind::NAV, "CheckManualOverride", false, "not in manual control mode", branch);
    return BT::NodeStatus::FAILURE;
  }

  blackboard->set<NavMode>("current_mode", NavMode::MANUAL);
  detail::logTransition(
    detail::TreeKind::NAV, "CheckManualOverride", true, "manual control active", branch);
  return BT::NodeStatus::SUCCESS;
}

// --------------------- CheckInStairsZone ----------------------
CheckInStairsZone::CheckInStairsZone(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
  // 构造函数：初始化节点，不需要复杂操作
}

BT::PortsList CheckInStairsZone::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckInStairsZone::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");

  const auto current_pose = blackboard->get<geometry_msgs::msg::Pose>("current_pose");

  double x = current_pose.position.x;
  double y = current_pose.position.y;

  bool in_stairs_zone = false;
  for (const auto & zone : stairs_zone) {
    if (zone.contains({x, y, 0.0})) {
      in_stairs_zone = true;
      break;
    }
  }

  {
    std::ostringstream stairs_detail;
    stairs_detail << "pos=(" << x << ", " << y << ")";
    detail::logTransition(
      detail::TreeKind::NAV, "CheckInStairsZone", in_stairs_zone, stairs_detail.str(), branch);
  }

  return in_stairs_zone ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------- CheckNoAllyBelowStairs ----------------------
CheckNoAllyBelowStairs::CheckNoAllyBelowStairs(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckNoAllyBelowStairs::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckNoAllyBelowStairs::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const auto allies = blackboard->get<std::vector<AllyRobotInfo>>("allies_info");
  bool ally_below = false;
  for (const auto & ally : allies) {
    for (const auto & zone : stairs_lower_safe_zone) {
      if (zone.contains({ally.position.position.x, ally.position.position.y, 0.0})) {
        ally_below = true;
        break;
      }
    }
    if (ally_below) {
      break;
    }
  }

  const bool clear = !ally_below;
  detail::logTransition(
    detail::TreeKind::NAV, "CheckNoAllyBelowStairs", clear, clear ? "area clear" : "ally detected", branch);
  return clear ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------- CheckTacticalModeCondition ----------------------
CheckTacticalModeCondition::CheckTacticalModeCondition(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckTacticalModeCondition::providedPorts()
{
  return {BT::InputPort<std::string>("mode"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckTacticalModeCondition::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const std::string mode = getInput<std::string>("mode").value_or("normal");
  TacticalMode expected_mode = TacticalMode::BALANCED;
  if (mode == "attack") {
    expected_mode = TacticalMode::OFFENSIVE;
  } else if (mode == "defend") {
    expected_mode = TacticalMode::DEFENSIVE;
  }
  const auto current_mode = blackboard->get<TacticalMode>("tactical_mode");
  const bool active = (current_mode == expected_mode);
  {
    std::ostringstream tactical_detail;
    tactical_detail << "mode=" << mode << ", current_tactical_mode=" << static_cast<int>(current_mode)
                    << ", expected_mode=" << static_cast<int>(expected_mode);
    detail::logTransition(
      detail::TreeKind::NAV, "CheckTacticalModeCondition", active, tactical_detail.str(), branch);
  }
  return active ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace rm_bt_decision
