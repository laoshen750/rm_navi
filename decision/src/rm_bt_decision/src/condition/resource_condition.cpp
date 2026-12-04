#include "rm_bt_decision/condition/resource_condition.hpp"
#include "rm_bt_decision/utils/area.hpp"
#include "rm_bt_decision/utils/nav_zone.hpp"

#include <geometry_msgs/msg/pose.hpp>
#include <sstream>

namespace rm_bt_decision {

// ------------------- 判断金币是否达到阈值 -------------------
CheckCoinRemaining::CheckCoinRemaining(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckCoinRemaining::providedPorts()
{
  return {BT::InputPort<int>("threshold", 10, "Gold threshold"),
    // 两种判断方式，大于等于、小于阈值
    BT::InputPort<std::string>("mode", "greater", "greater or less"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckCoinRemaining::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const int threshold = getInput<int>("threshold").value_or(10);
  const std::string mode = getInput<std::string>("mode").value_or("greater");
  const int coin = blackboard->get<int>("coin_remaining");

  const bool active = (mode == "less") ? (coin < threshold) : (coin >= threshold);
  return active ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- 监测血量下降，受伤后进入冷却状态 -------------------
CheckEngagedSafeResponse::CheckEngagedSafeResponse(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckEngagedSafeResponse::providedPorts()
{
  // 最起码5s不掉血才能解除冷却状态
  return {BT::InputPort<double>("stable_seconds", 5.0, "Cooldown after health drop"),
    BT::InputPort<int>("exit_mode", -1, "Mode to exit to on health drop"),
    BT::InputPort<std::string>("exit_blackboard_key", "", "Blackboard key to set on exit"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckEngagedSafeResponse::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const double stable_seconds = getInput<double>("stable_seconds").value_or(5.0);
  const int exit_mode = getInput<int>("exit_mode").value_or(-1);
  const std::string exit_key = getInput<std::string>("exit_blackboard_key").value_or("");

  const float health = blackboard->get<float>("health");
  const auto now = std::chrono::steady_clock::now();

  // 首次 tick 仅记录基线血量不进行后续判断，避免 last_health_(=FLT_MAX) 造成 health_dropped 恒为 true 的误触发。
  if (!initialized_) {
    initialized_ = true;
    last_health_ = health;
    last_health_change_time_ = now;
    return BT::NodeStatus::SUCCESS;
  }

  const bool health_dropped = (last_health_ - health) > 1e-3;
  if (health_dropped) {
    last_health_change_time_ = now;
    if (exit_mode >= 0) {
      // 配置了exit_mode时才会改变导航模式
      blackboard->set<NavMode>("current_mode", static_cast<NavMode>(exit_mode));
    }
    if (!exit_key.empty()) {
      // 可以向行为树其他部分呢发出信号
      blackboard->set<bool>(exit_key, true);
    }
    cooldown_active_ = true;
  }

  last_health_ = health;

  // 进入冷却期
  if (cooldown_active_) {
    const double stable_duration = std::chrono::duration<double>(now - last_health_change_time_).count();
    if (stable_duration < stable_seconds) {
      return BT::NodeStatus::FAILURE;
    }
    cooldown_active_ = false;
  }

  if (!exit_key.empty()) {
    blackboard->set<bool>(exit_key, false);
  }

  return BT::NodeStatus::SUCCESS;
}

// ------------------- 根据远程兑换成功次数和时间限制远程兑换触发频率 -------------------
// 这个节点返回SUCCESS才能兑换
CheckRemoteExchangeCooldown::CheckRemoteExchangeCooldown(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckRemoteExchangeCooldown::providedPorts()
{
  return {BT::InputPort<double>("cooldown_seconds", 6.0, "Cooldown after exchange"),
    BT::InputPort<std::string>(
      "exchange_count_key", "remote_ammo_exchange_count", "Blackboard key for successful exchange count"),}
}

BT::NodeStatus CheckRemoteExchangeCooldown::tick()
{
  auto blackboard = config().blackboard;
  const double cooldown_seconds = getInput<double>("cooldown_seconds").value_or(6.0);
  // 买弹或者买血
  const std::string exchange_count_key =
    getInput<std::string>("exchange_count_key").value_or("remote_ammo_exchange_count");
  const int current_count = blackboard->get<int>(exchange_count_key);
  const auto now = std::chrono::steady_clock::now();

  // 初始化为非冷却状态
  if (!initialized_) {
    last_exchange_count_ = current_count;
    last_exchange_time_ = now - std::chrono::seconds(static_cast<long>(cooldown_seconds) +
                                                     1); 
    initialized_ = true;
  }

  // 兑换次数增加，冷却时间重新计算
  if (current_count > last_exchange_count_) {
    last_exchange_count_ = current_count;
    last_exchange_time_ = now;
  }

  const double elapsed = std::chrono::duration<double>(now - last_exchange_time_).count();
  const bool in_cooldown = elapsed < cooldown_seconds;

  if (!in_cooldown) {
    last_exchange_count_ = current_count;
    last_exchange_time_ = now;
  }
  return in_cooldown ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
}

// ------------------- 限制普通兑换操作的触发频率 -------------------
CheckNormalExchangeCooldown::CheckNormalExchangeCooldown(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckNormalExchangeCooldown::providedPorts()
{
  return {BT::InputPort<double>("cooldown_seconds", 1.5, "Cooldown after normal exchange"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckNormalExchangeCooldown::tick()
{
  const std::string branch = getInput<std::string>("branch").value_or("");
  const double cooldown_seconds = getInput<double>("cooldown_seconds").value_or(1.5);
  const auto now = std::chrono::steady_clock::now();

  // 1. 初始化：开局将上一次兑换时间设为很久以前，确保第一次能够顺利放行
  if (!initialized_) {
    last_exchange_time_ = now - std::chrono::seconds(static_cast<long>(cooldown_seconds + 1.0));
    initialized_ = true;
  }

  // 2. 计算距离上次放行经过的时间
  const double elapsed = std::chrono::duration<double>(now - last_exchange_time_).count();
  const bool in_cooldown = elapsed < cooldown_seconds;

  // 3. 核心防抖逻辑：如果不处于冷却，意味着本次 tick 会返回 SUCCESS 并触发后续买弹动作。
  if (!in_cooldown) {
    last_exchange_time_ = now;
  }
  return in_cooldown ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
}

// ------------------- 判断是否还有剩余弹药兑换次数 -------------------
CheckRemainingAmmoExchange::CheckRemainingAmmoExchange(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckRemainingAmmoExchange::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckRemainingAmmoExchange::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const int remaining = blackboard->get<int>("remaining_ammo_exchange");
  const bool available = remaining > 0;
 
  return available ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- 判断机器人当前位置是否在指定区域 -------------------
CheckInZone::CheckInZone(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckInZone::providedPorts()
{
  return {BT::InputPort<std::string>("zone_name",
            "",
            "Zone: enemy_defense/own_defense/highland/own_outpost_zone/enemy_outpost_zone/"
            "own_supply_zone/enemy_supply_zone"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckInZone::tick()
{
  auto blackboard = config().blackboard;
  const std::string zone_name = getInput<std::string>("zone_name").value_or("");
  const auto current_pose = blackboard->get<geometry_msgs::msg::Pose>("current_pose");

  const Point2D point{current_pose.position.x, current_pose.position.y, 0.0};
  bool in_zone = false;

  if (zone_name == "enemy_defense") {
    in_zone = enemy_defense_zone.contains(point);
  } else if (zone_name == "own_defense") {
    in_zone = own_defense_zone.contains(point);
  } else if (zone_name == "highland") {
    in_zone = highland_zone.contains(point);
  } else if (zone_name == "own_outpost_zone") {
    in_zone = own_outpost_buff_zone.contains(point);
  } else if (zone_name == "enemy_outpost_zone") {
    in_zone = enemy_outpost_buff_zone.contains(point);
  } else if (zone_name == "own_supply_zone") {
    in_zone = own_supply_zone.contains(point);
  } else if (zone_name == "enemy_supply_zone") {
    in_zone = enemy_supply_zone.contains(point);
  }

  return in_zone ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- 判断是否允许免费复活 -------------------
CheckCanFreeResurrect::CheckCanFreeResurrect(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckCanFreeResurrect::providedPorts()
{
  return {};
}

BT::NodeStatus CheckCanFreeResurrect::tick()
{
  auto blackboard = config().blackboard;
  const bool can = blackboard->get<bool>("can_free_resurrect");
  return can ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- 根据大小能量机关状态值判断是否满足能量条件 -------------------
CheckEnergyActive::CheckEnergyActive(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckEnergyActive::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckEnergyActive::tick()
{
  auto blackboard = config().blackboard;
  const int big_energy = blackboard->get<int>("big_energy_status");
  const int small_energy = blackboard->get<int>("small_energy_status");
  const bool active = big_energy == 0 || small_energy == 0 || big_energy == 2 || small_energy == 2;
  
  return active ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- 是否允许激活能量机关 -------------------
// 根据读入的黑板数据判断
CheckCanActivateEnergy::CheckCanActivateEnergy(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckCanActivateEnergy::providedPorts()
{
  return {};
}

BT::NodeStatus CheckCanActivateEnergy::tick()
{
  auto blackboard = config().blackboard;
  const bool can = blackboard->get<bool>("can_activate_energy");
  return can ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace rm_bt_decision