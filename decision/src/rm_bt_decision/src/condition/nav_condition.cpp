#include "rm_bt_decision/condition/nav_condition.hpp"
#include "rm_bt_decision/utils/area.hpp"
#include <cmath>
#include <iostream>
#include <sstream>

namespace rm_bt_decision {
// ------------------- 是否应该撤退，何时撤退 -------------------
CheckRetreatCondition::CheckRetreatCondition(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckRetreatCondition::providedPorts()
{
  return {
    BT::InputPort<float>("health_threshold"),
    BT::InputPort<float>("recovery_threshold"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging"),
  };
}

BT::NodeStatus CheckRetreatCondition::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  auto health_threshold_ = getInput<float>("health_threshold").value_or(50.0f);
  auto recovery_threshold_ = getInput<float>("recovery_threshold").value_or(50.0f);

  auto health = blackboard->get<float>("health");
  auto current_mode = blackboard->get<NavMode>("current_mode");

  BT::NodeStatus result = BT::NodeStatus::FAILURE;
  if (current_mode == NavMode::RETREAT) {
    if (health >= recovery_threshold_) {
      blackboard->set<NavMode>("current_mode", NavMode::PATROL);
      result = BT::NodeStatus::FAILURE;
    } else {
      result = BT::NodeStatus::SUCCESS;
    }
  } else if (health < health_threshold_) {
    blackboard->set<NavMode>("current_mode", NavMode::RETREAT);
    result = BT::NodeStatus::SUCCESS;
  }

  const bool active = (result == BT::NodeStatus::SUCCESS);
  std::ostringstream retreat_detail;
  retreat_detail << "health=" << health << ", health_threshold=" << health_threshold_
                 << ", recovery_threshold=" << recovery_threshold_ << ", current_mode=" << current_mode;
  detail::logTransition(
    detail::TreeKind::NAV, "CheckRetreatCondition", active, retreat_detail.str(), branch);

  return result;
}

// ------------------- 判断是否处于指定的比赛窗口 -------------------
CheckGameTimeWindow::CheckGameTimeWindow(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckGameTimeWindow::providedPorts()
{
  return {
    BT::InputPort<int>("min_remaining", 0, "Minimum remaining match time, inclusive"),
    BT::InputPort<int>("max_remaining", 420, "Maximum remaining match time, inclusive"),
    BT::InputPort<bool>("require_game_started", true, "Require referee game_status == 4"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging"),
  };
}

BT::NodeStatus CheckGameTimeWindow::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const int min_remaining = getInput<int>("min_remaining").value_or(0);
  const int max_remaining = getInput<int>("max_remaining").value_or(420);
  const bool require_game_started = getInput<bool>("require_game_started").value_or(true);
  const int game_time_remaining = blackboard->get<int>("game_time_remaining");
  const int game_status = blackboard->get<int>("game_status");

  const bool game_started = !require_game_started || game_status == 4;
  const bool in_window =
    game_started && game_time_remaining >= min_remaining && game_time_remaining <= max_remaining;

  std::ostringstream oss;
  oss << "game_time_remaining=" << game_time_remaining << ", min=" << min_remaining
      << ", max=" << max_remaining << ", game_status=" << game_status
      << ", require_game_started=" << require_game_started;
  detail::logTransition(detail::TreeKind::NAV, "CheckGameTimeWindow", in_window, oss.str(), branch);

  return in_window ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- 监测并记忆比赛最后两分钟内的大能量机关状态 -------------------
CheckBigEnergyActive::CheckBigEnergyActive(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckBigEnergyActive::providedPorts()
{
  return {BT::InputPort<int>("active_status", 1, "Big energy active status value"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckBigEnergyActive::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const int active_status = getInput<int>("active_status").value_or(1);
  const int big_energy_status = blackboard->get<int>("big_energy_status");
  const int game_status = blackboard->get<int>("game_status");
  const int game_time_remaining = blackboard->get<int>("game_time_remaining");
  const bool in_last_two_minutes =
    game_status == 4 && game_time_remaining >= 0 && game_time_remaining <= 120;

  bool active = false;
  if (!in_last_two_minutes) {
    energy_activated = false;
  } else {
    if (big_energy_status == active_status) {
      energy_activated = true;
    }
    active = energy_activated;
  }

  std::ostringstream oss;
  oss << "game_status=" << game_status << ", game_time_remaining=" << game_time_remaining
      << ", in_last_two_minutes=" << in_last_two_minutes
      << ", big_energy_status=" << big_energy_status << ", active_status=" << active_status
      << ", energy_activated=" << energy_activated;
  detail::logTransition(detail::TreeKind::NAV, "CheckBigEnergyActive", active, oss.str(), branch);

  return active ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- 判断敌方前哨是否存在，并切换导航模式 -------------------
CheckOutpostRemained::CheckOutpostRemained(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckOutpostRemained::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckOutpostRemained::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");

  auto enemy_outpost_destroyed = blackboard->get<bool>("enemy_outpost_destroyed");
  const bool outpost_remained = !enemy_outpost_destroyed;

  detail::logTransition(detail::TreeKind::NAV,
    "CheckOutpostRemained",
    outpost_remained,
    outpost_remained ? "enemy outpost remained" : "enemy outpost destroyed",
    branch);

  // 如果前哨站还在，切换到响应模式
  if (outpost_remained) {
    blackboard->set<NavMode>("current_mode", NavMode::RESPONSE);
    return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::FAILURE;
}

// ------------------- 维护前哨自动攻击、撤退、结束等状态 -------------------
UpdateOutpostAttackState::UpdateOutpostAttackState(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList UpdateOutpostAttackState::providedPorts()
{
  return {
    BT::InputPort<float>(
      "retreat_health_threshold", 25.0f, "Retreat threshold of sentry health percentage"),
    BT::InputPort<float>(
      "recovery_health_threshold", 90.0f, "Health percentage required to finish retreat"),
    BT::InputPort<double>(
      "enhanced_defend_seconds", 5.0, "Enhanced defend duration for each retreat"),
    BT::InputPort<int>("max_retreat_count", 3, "Maximum automatic outpost retreat count"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging"),
  };
}

BT::NodeStatus UpdateOutpostAttackState::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const float retreat_health_threshold =
    getInput<float>("retreat_health_threshold").value_or(25.0f);
  const float recovery_health_threshold =
    getInput<float>("recovery_health_threshold").value_or(90.0f);
  const double enhanced_defend_seconds =
    getInput<double>("enhanced_defend_seconds").value_or(5.0);
  const int max_retreat_count = getInput<int>("max_retreat_count").value_or(3);

  const int game_status = blackboard->get<int>("game_status");
  const int game_time_remaining = blackboard->get<int>("game_time_remaining");
  const int enemy_outpost_health = blackboard->get<int>("enemy_outpost_health");
  const float health = blackboard->get<float>("health");
  const auto now = std::chrono::steady_clock::now();

  const bool pregame_reset = game_status != 4 && game_time_remaining >= 410;
  const bool new_match_started =
    game_status == 4 && previous_game_status_ != 4 && game_time_remaining >= 410;
  previous_game_status_ = game_status;

  if ((pregame_reset && !pregame_reset_done_) || new_match_started) {
    phase_ = Phase::WAITING;
    retreat_count_ = 0;
    retreat_start_time_ = std::chrono::steady_clock::time_point{};
    blackboard->set<bool>("enemy_outpost_destroyed", false);
    blackboard->set<NavMode>("current_mode", NavMode::PATROL);
    pregame_reset_done_ = true;
  } else if (game_status == 4) {
    pregame_reset_done_ = false;
  }

  bool enemy_outpost_destroyed = blackboard->get<bool>("enemy_outpost_destroyed");

  if (game_status == 4) {
    if (phase_ == Phase::WAITING) {
      if (enemy_outpost_health > 0 && !enemy_outpost_destroyed) {
        phase_ = Phase::AUTO_ATTACK;
      } else if (enemy_outpost_health <= 0) {
        blackboard->set<bool>("enemy_outpost_destroyed", true);
        enemy_outpost_destroyed = true;
        phase_ = Phase::DONE;
      }
    } else if (phase_ == Phase::AUTO_ATTACK) {
      if (enemy_outpost_destroyed) {
        // Preserve the existing B-key toggle: an external true stops automatic attack.
        phase_ = Phase::DONE;
      } else if (enemy_outpost_health <= 0) {
        blackboard->set<bool>("enemy_outpost_destroyed", true);
        enemy_outpost_destroyed = true;
        blackboard->set<NavMode>("current_mode", NavMode::PATROL);
        phase_ = Phase::DONE;
      } else if (health <= retreat_health_threshold) {
        ++retreat_count_;
        retreat_start_time_ = now;
        phase_ = Phase::RETREAT;
      }
    } else if (phase_ == Phase::RETREAT) {
      if (enemy_outpost_health <= 0 && !enemy_outpost_destroyed) {
        blackboard->set<bool>("enemy_outpost_destroyed", true);
        enemy_outpost_destroyed = true;
      }

      const double retreat_elapsed =
        std::chrono::duration<double>(now - retreat_start_time_).count();
      const bool defend_finished = retreat_elapsed >= enhanced_defend_seconds;
      const bool health_recovered = health >= recovery_health_threshold;
      if (defend_finished && health_recovered) {
        const bool auto_attack_finished = enemy_outpost_health <= 0 || enemy_outpost_destroyed ||
                                          retreat_count_ >= max_retreat_count;
        blackboard->set<bool>("enemy_outpost_destroyed", auto_attack_finished);
        blackboard->set<NavMode>("current_mode", NavMode::PATROL);
        phase_ = auto_attack_finished ? Phase::DONE : Phase::AUTO_ATTACK;
      }
    }
  }

  bool auto_attack_active = false;
  bool manual_attack_active = false;
  bool retreat_active = false;
  bool enhanced_defend_active = false;
  if (game_status == 4) {
    auto_attack_active = phase_ == Phase::AUTO_ATTACK;
    manual_attack_active = phase_ == Phase::DONE &&
                           !blackboard->get<bool>("enemy_outpost_destroyed");
    retreat_active = phase_ == Phase::RETREAT;
    if (retreat_active) {
      const double retreat_elapsed =
        std::chrono::duration<double>(now - retreat_start_time_).count();
      enhanced_defend_active = retreat_elapsed < enhanced_defend_seconds;
    }
  }

  blackboard->set<bool>("outpost_auto_attack_active", auto_attack_active);
  blackboard->set<bool>("outpost_manual_attack_active", manual_attack_active);
  blackboard->set<bool>("outpost_retreat_active", retreat_active);
  blackboard->set<bool>("outpost_enhanced_defend_active", enhanced_defend_active);
  blackboard->set<int>("outpost_retreat_count", retreat_count_);

  const char * phase_name = "waiting";
  if (phase_ == Phase::AUTO_ATTACK) {
    phase_name = "auto_attack";
  } else if (phase_ == Phase::RETREAT) {
    phase_name = "retreat";
  } else if (phase_ == Phase::DONE) {
    phase_name = "done";
  }
  std::ostringstream oss;
  oss << "phase=" << phase_name << ", self_health=" << health
      << ", enemy_outpost_health=" << enemy_outpost_health
      << ", retreat_count=" << retreat_count_
      << ", enemy_outpost_destroyed=" << blackboard->get<bool>("enemy_outpost_destroyed");
  detail::logTransition(
    detail::TreeKind::NAV, "UpdateOutpostAttackState", retreat_active, oss.str(), branch);

  return BT::NodeStatus::SUCCESS;
}

// ------------------- CheckOutpostAttackState -------------------
CheckOutpostAttackState::CheckOutpostAttackState(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckOutpostAttackState::providedPorts()
{
  return {
    BT::InputPort<std::string>("state", "Outpost strategy state to check"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging"),
  };
}

BT::NodeStatus CheckOutpostAttackState::tick()
{
  auto blackboard = config().blackboard;
  const auto state = getInput<std::string>("state");
  if (!state) {
    throw BT::RuntimeError("missing required input [state]: ", state.error());
  }
  const std::string branch = getInput<std::string>("branch").value_or("");

  bool active = false;
  if (state.value() == "auto_attack") {
    active = blackboard->get<bool>("outpost_auto_attack_active");
  } else if (state.value() == "manual_attack") {
    active = blackboard->get<bool>("outpost_manual_attack_active");
  } else if (state.value() == "retreat") {
    active = blackboard->get<bool>("outpost_retreat_active");
  } else if (state.value() == "enhanced_defend") {
    active = blackboard->get<bool>("outpost_enhanced_defend_active");
  } else {
    throw BT::RuntimeError("unsupported outpost attack state: ", state.value());
  }

  detail::logTransition(
    detail::TreeKind::NAV, "CheckOutpostAttackState", active, "state=" + state.value(), branch);
  return active ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- 修改敌方前哨站状态标志 -------------------
SetEnemyOutpostDestroyed::SetEnemyOutpostDestroyed(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList SetEnemyOutpostDestroyed::providedPorts()
{
  return {BT::InputPort<bool>("enemy_outpost_destroyed", "Target enemy outpost destroyed state"),
    BT::InputPort<bool>(
      "exit_outpost_mode", false, "Set nav mode to patrol when disabling outpost response"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus SetEnemyOutpostDestroyed::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const auto target_destroyed = getInput<bool>("enemy_outpost_destroyed");
  if (!target_destroyed) {
    throw BT::RuntimeError("missing required input [enemy_outpost_destroyed]: ", target_destroyed.error());
  }
  const bool exit_outpost_mode = getInput<bool>("exit_outpost_mode").value_or(false);

  const bool enemy_outpost_destroyed = blackboard->get<bool>("enemy_outpost_destroyed");
  if (enemy_outpost_destroyed != target_destroyed.value()) {
    blackboard->set<bool>("enemy_outpost_destroyed", target_destroyed.value());
    if (exit_outpost_mode && target_destroyed.value()) {
      blackboard->set<NavMode>("current_mode", NavMode::PATROL);
    }

    std::ostringstream oss;
    oss << "enemy_outpost_destroyed " << enemy_outpost_destroyed << " -> " << target_destroyed.value()
        << ", exit_outpost_mode=" << exit_outpost_mode;
    detail::logTransition(detail::TreeKind::NAV, "SetEnemyOutpostDestroyed", true, oss.str(), branch);
    return BT::NodeStatus::SUCCESS;
  }

  std::ostringstream oss;
  oss << "enemy_outpost_destroyed already " << enemy_outpost_destroyed;
  detail::logTransition(detail::TreeKind::NAV, "SetEnemyOutpostDestroyed", false, oss.str(), branch);
  return BT::NodeStatus::FAILURE;
}

// ------------------- 记录是否登上过高地，并控制高地备用策略 -------------------
UpdateHighlandFallbackState::UpdateHighlandFallbackState(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList UpdateHighlandFallbackState::providedPorts()
{
  return {BT::InputPort<int>(
            "cutoff_remaining", 340, "Enable fallback at or below this remaining match time"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus UpdateHighlandFallbackState::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const int cutoff_remaining = getInput<int>("cutoff_remaining").value_or(340);
  const int game_time_remaining = blackboard->get<int>("game_time_remaining");
  const int game_status = blackboard->get<int>("game_status");

  bool highland_reached_once = blackboard->get<bool>("highland_reached_once");
  bool highland_fallback_active = blackboard->get<bool>("highland_fallback_active");

  // Clear the per-match latch around the referee pregame-to-running transition. The
  // remaining-time guard prevents a transient status change later in the match from
  // releasing an already active fallback.
  const bool pregame_reset = game_status != 4 && game_time_remaining >= 410;
  const bool new_match_started =
    game_status == 4 && previous_game_status_ != 4 && game_time_remaining >= 410;
  previous_game_status_ = game_status;
  if (pregame_reset || new_match_started) {
    highland_reached_once = false;
    highland_fallback_active = false;
    blackboard->set<bool>("highland_reached_once", false);
    blackboard->set<bool>("highland_fallback_active", false);
  }

  if (game_status == 4 && !highland_fallback_active) {
    const auto current_pose = blackboard->get<geometry_msgs::msg::Pose>("current_pose");
    const Point2D current_point{current_pose.position.x, current_pose.position.y, 0.0};

    // Check the current pose before the cutoff so entering the highland exactly at
    // the boundary is recorded as a successful climb.
    if (!highland_reached_once && highland_zone.contains(current_point)) {
      highland_reached_once = true;
      blackboard->set<bool>("highland_reached_once", true);
    }

    if (!highland_reached_once && game_time_remaining <= cutoff_remaining) {
      highland_fallback_active = true;
      blackboard->set<bool>("highland_fallback_active", true);
    }
  }

  std::ostringstream reached_detail;
  reached_detail << "game_status=" << game_status << ", game_time_remaining=" << game_time_remaining
                 << ", cutoff_remaining=" << cutoff_remaining;
  detail::logTransition(detail::TreeKind::NAV,
    "HighlandReachedOnce",
    highland_reached_once,
    reached_detail.str(),
    branch);

  std::ostringstream fallback_detail;
  fallback_detail << "game_status=" << game_status << ", game_time_remaining=" << game_time_remaining
                  << ", cutoff_remaining=" << cutoff_remaining
                  << ", highland_reached_once=" << highland_reached_once;
  detail::logTransition(detail::TreeKind::NAV,
    "HighlandFallbackActive",
    highland_fallback_active,
    fallback_detail.str(),
    branch);

  return BT::NodeStatus::SUCCESS;
}

// ------------------- 判断高地备用策略是否已经激活 -------------------
CheckHighlandFallbackActive::CheckHighlandFallbackActive(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckHighlandFallbackActive::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckHighlandFallbackActive::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const bool active = blackboard->get<bool>("highland_fallback_active");

  detail::logTransition(detail::TreeKind::NAV,
    "CheckHighlandFallbackActive",
    active,
    active ? "highland fallback enabled" : "highland fallback disabled",
    branch);
  return active ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- 判断己方前哨站是否存活 -------------------
CheckOwnOutpostAlive::CheckOwnOutpostAlive(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckOwnOutpostAlive::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckOwnOutpostAlive::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const int own_outpost_health = blackboard->get<int>("own_outpost_health");
  const bool alive = own_outpost_health > 0;

  std::ostringstream oss;
  oss << "own_outpost_health=" << own_outpost_health;
  detail::logTransition(detail::TreeKind::NAV, "CheckOwnOutpostAlive", alive, oss.str(), branch);

  return alive ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// ------------------- CheckOutpostSafeResponse -------------------
CheckOutpostSafeResponse::CheckOutpostSafeResponse(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckOutpostSafeResponse::providedPorts()
{
  return {
    BT::InputPort<double>("stable_seconds", 5.0, "Required stable-health duration to release cooldown"),
    BT::InputPort<bool>("require_response_mode", false, "Require current nav mode to be RESPONSE"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckOutpostSafeResponse::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const double stable_seconds = getInput<double>("stable_seconds").value_or(5.0);
  const bool require_response_mode = getInput<bool>("require_response_mode").value_or(false);

  const float health = blackboard->get<float>("health");
  auto current_mode = blackboard->get<NavMode>("current_mode");
  const bool outpost_remained = !blackboard->get<bool>("enemy_outpost_destroyed");
  const auto now = std::chrono::steady_clock::now();

  // 首次 tick 仅记录基线血量，避免 last_health_(=FLT_MAX) 造成 health_dropped 恒为 true 的误触发。
  if (!initialized_) {
    initialized_ = true;
    last_health_ = health;
    last_health_change_time_ = now;
  }

  const bool health_dropped = (last_health_ - health) > 1e-3;
  if (health_dropped) {
    last_health_change_time_ = now;
  }
  if (current_mode == NavMode::RESPONSE && health_dropped) {
    cooldown_active_ = true;
    blackboard->set<NavMode>("current_mode", NavMode::PATROL);
    current_mode = NavMode::PATROL;
  }

  last_health_ = health;

  if (!outpost_remained) {
    cooldown_active_ = false;
    blackboard->set("outpost_safe_cooldown_active", false);
    detail::logTransition(
      detail::TreeKind::NAV, "CheckOutpostSafeResponse", false, "enemy outpost destroyed", branch);
    return BT::NodeStatus::FAILURE;
  }

  if (cooldown_active_) {
    const double stable_duration = std::chrono::duration<double>(now - last_health_change_time_).count();
    if (stable_duration < stable_seconds) {
      blackboard->set("outpost_safe_cooldown_active", true);
      {
        std::ostringstream safe_detail;
        safe_detail << "cooldown active, stable_duration=" << stable_duration
                    << ", stable_seconds=" << stable_seconds;
        detail::logTransition(
          detail::TreeKind::NAV, "CheckOutpostSafeResponse", false, safe_detail.str(), branch);
      }
      return BT::NodeStatus::FAILURE;
    }
    cooldown_active_ = false;
  }

  blackboard->set("outpost_safe_cooldown_active", false);
  const bool active = require_response_mode ? (current_mode == static_cast<int>(NavMode::RESPONSE)) : true;
  {
    std::ostringstream safe_detail;
    safe_detail << "health=" << health << ", current_mode=" << current_mode
                << ", require_response_mode=" << require_response_mode
                << ", cooldown_active=" << cooldown_active_;
    detail::logTransition(
      detail::TreeKind::NAV, "CheckOutpostSafeResponse", active, safe_detail.str(), branch);
  }
  return active ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------- 判断弹药是否低于阈值 ----------------------
CheckAmmoLow::CheckAmmoLow(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckAmmoLow::providedPorts()
{
  return {BT::InputPort<int>("ammo_threshold", 100, "Low ammo threshold"),
    BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckAmmoLow::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const int threshold = getInput<int>("ammo_threshold").value_or(100);
  const int ammo = blackboard->get<int>("bullets_remaining");
  const bool low = ammo < threshold;

  {
    std::ostringstream ammo_detail;
    ammo_detail << "ammo=" << ammo << ", threshold=" << threshold;
    detail::logTransition(detail::TreeKind::NAV, "CheckAmmoLow", low, ammo_detail.str(), branch);
  }
  return low ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// --------------------- 判断己方堡垒占领状态是否为零 ----------------------
CheckOwnFortIdle::CheckOwnFortIdle(const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
}

BT::PortsList CheckOwnFortIdle::providedPorts()
{
  return {BT::InputPort<std::string>("branch", "", "Branch/sequence tag for logging")};
}

BT::NodeStatus CheckOwnFortIdle::tick()
{
  auto blackboard = config().blackboard;
  const std::string branch = getInput<std::string>("branch").value_or("");
  const int fort_status = blackboard->get<int>("fort_occupation_status");
  const bool idle = fort_status == 0;
  {
    std::ostringstream fort_detail;
    fort_detail << "fort_occupation_status=" << fort_status;
    detail::logTransition(detail::TreeKind::NAV, "CheckOwnFortIdle", idle, fort_detail.str(), branch);
  }
  return idle ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace rm_bt_decision