#include "behaviortree_cpp_v3/bt_factory.h"
#include "rm_bt_decision/condition/get_game_status.hpp"

#include <chrono>
#include <cstdint>
#include <string>

namespace rm_bt_decision {
namespace {
// 防御性编程，防止上游标签写错
constexpr const char *kValidKeys[] = {
    "ammo_remaining",
    "health",
    "enemy_base_health",
    "enemy_outpost_health",
    "game_status",
    "game_time_remaining",
    "own_base_hp",
    "own_outpost_hp",
};

bool isKnownKey(const std::string &key) {
  for (const auto *k : kValidKeys) {
    if (key == k) return true;
  }
  return false;
}

bool readValueFromBlackboard(const BT::Blackboard::Ptr &bb, const std::string &key, double &out){
  // Blackboard schema: health is float; the other supported keys are int.
  if (key == "health") {
    float value = 0.0f;
    if (!bb->get<float>(key, value)) return false;
    out = value;
  } else {
    int value = 0;
    if (!bb->get<int>(key, value)) return false;
    out = value;
  }
  return true;
}
}  // namespace

GetGameStatus::GetGameStatus(const std::string &name,
                             const BT::NodeConfiguration &config)
    : BT::ConditionNode(name, config) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  node_ = rclcpp::Node::make_shared("get_game_status_bt_node");
}

BT::NodeStatus GetGameStatus::tick() {
  // 读取token_key
  auto key_expected = getInput<std::string>("token_key");
  if (!key_expected) {
    RCLCPP_WARN(node_->get_logger(),
                "[%s] 读取 token_key 失败：%s",
                name().c_str(), key_expected.error().c_str());
    return BT::NodeStatus::FAILURE;
  }
  const std::string token_key = key_expected.value();

  if (!isKnownKey(token_key)) {
    RCLCPP_WARN(node_->get_logger(),
                "[%s] 未知 token_key '%s'",
                name().c_str(), token_key.c_str());
    return BT::NodeStatus::FAILURE;
  }

  // 读取 threshold_value
  auto threshold_expected = getInput<int>("threshold_value");
  if (!threshold_expected) {
    RCLCPP_WARN(node_->get_logger(),
                "[%s] 读取 threshold_value 失败：%s",
                name().c_str(), threshold_expected.error().c_str());
    return BT::NodeStatus::FAILURE;
  }
  const int threshold = threshold_expected.value();

  //  从黑板读取实际数值
  double current_value = 0.0;
  if (!readValueFromBlackboard(config().blackboard, token_key, current_value)) {
    RCLCPP_WARN(node_->get_logger(),
                "[%s] 黑板中未找到 token_key '%s' 对应数据，",
                name().c_str(), token_key.c_str());
    return BT::NodeStatus::FAILURE;
  }

  // 比较逻辑
  // 统一按 double 比较，阈值 int 提升为 double；对 int 语义无精度损失
  const bool pass = current_value >= static_cast<double>(threshold);

  RCLCPP_DEBUG(node_->get_logger(),
               "[%s] token_key='%s', value=%.2f, threshold=%d -> %s",
               name().c_str(), token_key.c_str(), current_value, threshold,
               pass ? "SUCCESS" : "FAILURE");

  return pass ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace rm_bt_decision

// Registered directly by BTManager; no plugin entry point in this executable.
