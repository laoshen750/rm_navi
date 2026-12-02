// Condintion：比较基地血量判断是否进攻基地,只有这一个条件

#include "rm_bt_decision/attack_strategy.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "rm_bt_interfaces/msg/robot_status.hpp"

namespace rm_bt_decision {

AttackStrategy::AttackStrategy(const std::string &name, const BT::NodeConfiguration &config)
    : BT::ConditionNode(name, config) {
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {
    throw std::runtime_error("Failed to get ROS node from blackboard");
  }

  hp_sub_ = node_->create_subscription<rm_bt_interfaces::msg::GameStatus>(
      "/all_robot_hp", 10,
      [this](const rm_decision_interfaces::msg::AllRobotHP::SharedPtr msg) {
        enemy_base_hp_.store(is_blue_ ? msg->red_base_hp : msg->blue_base_hp);
        our_base_hp_.store(is_blue_ ? msg->blue_base_hp : msg->red_base_hp);
      });

  status_sub_ = node_->create_subscription<rm_bt_interfaces::msg::RobotStatus>(
      "/robot_status", 10,
      [this](const rm_decision_interfaces::msg::RobotStatus::SharedPtr msg) {
        is_blue_.store(msg->team_color);
      });
}

BT::NodeStatus AttackStrategy::tick() {
  bool attack_enemy = enemy_base_hp_.load() < our_base_hp_.load();
  setOutput("attack_enemy_base", attack_enemy);
  return BT::NodeStatus::SUCCESS; // always succeed, just set output
}

} // namespace rm_bt_decision

BT_REGISTER_NODES(factory) {
  factory.registerNodeType<rm_bt_decision::AttackStrategy>("AttackStrategy");
} 

// /*
// 从param_manager中获得当前最大血量（哨兵）、允许最大血量差值
// 判断哨兵和对方步兵血量差值是否在阈值范围
// */

// #include "compare_hp_diff.hpp"
// #include "behaviortree_cpp_v3/bt_factory.h"
// #include "rm_bt_decision/parameter_manager.hpp"

// namespace rm_bt_decision {

// CompareHpDiff::CompareHpDiff(const std::string &name, const BT::NodeConfiguration &config)
// : BT::ConditionNode(name, config)
// {
//     node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
//     if (!node_) {
//         throw std::runtime_error("CompareHpDiff: Failed to get ROS node from blackboard");
//     }

//     // 初始化参数管理器
//     param_manager_ = ParameterManager::getInstance(node_);

//     self_sub_ = node_->create_subscription<rm_bt_interfaces::msg::RobotStatus>(
//         "/robot_status", 10,
//         [this](const rm_bt_interfaces::msg::RobotStatus::SharedPtr msg){
//             self_hp_.store(msg->current_hp);
//             is_blue_team_.store(msg->team_color);
//         });

//     all_hp_sub_ = node_->create_subscription<rm_bt_interfaces::msg::GameStatus>(
//         "/all_robot_hp", 10,
//         [this](const rm_bt_interfaces::msg::GameStatus::SharedPtr msg){
//             red_3_hp_.store(msg->red_3_robot_hp);
//             blue_3_hp_.store(msg->blue_3_robot_hp);
//         });
// }

// BT::NodeStatus CompareHpDiff::tick()
// {
//     int min_diff=0, max_diff=100000;
//     getInput("min_diff", min_diff);
//     getInput("max_diff", max_diff);

//     // 从参数管理器获取阈值参数
//     int max_self_hp = param_manager_->getHpThreshold("max");
//     int max_diff_threshold = param_manager_->getHpDiffThreshold("max");

//     uint16_t selfHP = self_hp_.load();
//     bool blue = is_blue_team_.load();
//     uint16_t enemyHP = blue ? red_3_hp_.load() : blue_3_hp_.load();

//     if(selfHP >= max_self_hp) {
//         RCLCPP_DEBUG(node_->get_logger(), "CompareHpDiff: Self HP %d >= %d, returning FAILURE", 
//                      selfHP, max_self_hp);
//         return BT::NodeStatus::FAILURE; // 自身血量未低于最大阈值
//     }

//     int diff = static_cast<int>(enemyHP) - static_cast<int>(selfHP);

//     // 使用参数化的最大差值阈值
//     bool upper_ok = (max_diff_threshold < 0) ? true : (diff <= max_diff_threshold);
//     bool cond = (diff >= min_diff) && upper_ok;

//     RCLCPP_DEBUG(node_->get_logger(), "CompareHpDiff: Self=%d, Enemy=%d, Diff=%d, Min=%d, Max=%d, Result=%s", 
//                  selfHP, enemyHP, diff, min_diff, max_diff_threshold, 
//                  cond ? "SUCCESS" : "FAILURE");

//     return cond ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
// }

// } // namespace rm_sentry_decision

// BT_REGISTER_NODES(factory){
//     factory.registerNodeType<rm_bt_decision::CompareHpDiff>("CompareHpDiff");
// } 

// #include "outpost_attack.hpp"
// #include "behaviortree_cpp_v3/bt_factory.h"
// #include "rm_sentry_decision/parameter_manager.hpp"

// namespace rm_bt_decision {

// OutpostAttack::OutpostAttack(
//     const std::string& name,
//     const BT::NodeConfiguration& config)
//   : BT::ConditionNode(name, config),
//     red_outpost_hp_(0),
//     blue_outpost_hp_(0),
//     is_blue_team_(false)
// {
//   // 从blackboard获取ROS2节点
//   node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  
//   // 创建前哨站血量订阅
//   outpost_status_sub_ = node_->create_subscription<rm_decision_interfaces::msg::GameStatus>(
//     "/game_detection_status", 10,
//     [this](const rm_decision_interfaces::msg::GameStatus::SharedPtr msg) {
//       red_outpost_hp_.store(msg->red_outpost_hp);
//       blue_outpost_hp_.store(msg->blue_outpost_hp);
//        is_blue_team_.store(msg->team_color);
//     });

//   // 创建队伍状态订阅（修正比较方式）
  
//   // 暂时注释掉参数管理器初始化，使用硬编码值测试
//   // param_manager_ = rm_sentry_decision::ParameterManager::getInstance(node_);
//   RCLCPP_INFO(node_->get_logger(), "OutpostAttack initialized with hardcoded values");
// }

// BT::NodeStatus OutpostAttack::tick() {
//   // 暂时使用硬编码值
//   int min_hp = -10000;  // 硬编码敌人阵亡阈值

//   // 根据最新队伍颜色计算敌我血量
//   bool blue = is_blue_team_.load();
//   int enemy_hp = blue ? red_outpost_hp_.load() : blue_outpost_hp_.load();

//   RCLCPP_INFO(
//     node_->get_logger(),
//     "OutpostAttack check - Team: %s, EnemyOutpostHP: %d, Result: %s",
//     blue ? "Blue" : "Red", enemy_hp, (enemy_hp > 0) ? "SUCCESS" : "FAILURE"
//   );

//   return (enemy_hp > 0) 
//     ? BT::NodeStatus::SUCCESS 
//     : BT::NodeStatus::FAILURE;
// }

// } // namespace rm_sentry_decision

// // v3版本注册方式
// BT_REGISTER_NODES(factory) {
//     factory.registerNodeType<rm_bt_decision::OutpostAttack>("OutpostAttack");
// }

/*
通过检验剩余弹药量和血量判断是否补给充足
*/

// #include "rm_bt_decision/recovered_enough.hpp"
// #include "behaviortree_cpp_v3/bt_factory.h"
// #include "rm_bt_decision/parameter_manager.hpp"

// namespace rm_bt_decision {

// RecoveredEnough::RecoveredEnough(const std::string &name, const BT::NodeConfiguration &config)
//     : BT::ConditionNode(name, config) {
//   node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
//   if (!node_) {
//     throw std::runtime_error("Failed to get ROS node from blackboard");
//   }

//   // 初始化参数管理器
//   param_manager_ = ParameterManager::getInstance(node_);

//   status_sub_ = node_->create_subscription<rm_bt_interfaces::msg::GameStatus>(
//       "/game_status", 10,
//       [this](const rm_bt_interfaces::msg::GameStatus::SharedPtr msg) {
//         current_hp_.store(msg->current_hp);
//         remaining_ammo_.store(msg->bullet_allowance_17mm); // 使用实际的17mm弹量
//         // 移除 shooter_heat 订阅，只使用 bullet_allowance_17mm
//       });

//   // Subscribe bullet allowance for actual ammo count
//   // bullet_sub_ = node_->create_subscription<rm_decision_interfaces::msg::BulletAllowance>(
//   //     "/bullet_allowance", 10,
//   //     [this](const rm_decision_interfaces::msg::BulletAllowance::SharedPtr msg) {
//   //       remaining_ammo_.store(msg->bullet_allowance_17mm); // 使用实际的17mm弹量
//   //     });
// }

// BT::NodeStatus RecoveredEnough::tick() {
//   // 从参数管理器获取恢复阈值
//   int recovery_hp = param_manager_->getHpThreshold("recovery");
//   int recovery_ammo = param_manager_->getAmmoThreshold("recovery");

//   if (current_hp_.load() >= recovery_hp && remaining_ammo_.load() >= recovery_ammo) {
//     RCLCPP_DEBUG(node_->get_logger(), "RecoveredEnough: HP=%d>=%d, Ammo=%d>=%d", 
//                  current_hp_.load(), recovery_hp, remaining_ammo_.load(), recovery_ammo);
//     return BT::NodeStatus::SUCCESS;
//   }
  
//   RCLCPP_DEBUG(node_->get_logger(), "RecoveredEnough: Not recovered yet - HP=%d<%d or Ammo=%d<%d", 
//                current_hp_.load(), recovery_hp, remaining_ammo_.load(), recovery_ammo);
//   return BT::NodeStatus::FAILURE;
// }

// } // namespace rm_sentry_decision

// BT_REGISTER_NODES(factory) {
//   factory.registerNodeType<rm_bt_decision::RecoveredEnough>("RecoveredEnough");
// } 

/*
根据剩余弹药量和当前血量判断机器人状态是否OK
*/

// #include "rm_bt_decision/robot_status_sub_optimized.hpp"
// #include "behaviortree_cpp_v3/bt_factory.h"

// namespace rm_bt_decision {

// RobotStatusSubOptimized::RobotStatusSubOptimized(
//     const std::string& name,
//     const BT::NodeConfiguration& config)
//   : BT::ConditionNode(name, config)
// {
//     // 从黑板获取ROS节点
//     node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
//     if (!node_) {
//         throw std::runtime_error("Failed to get ROS node from blackboard");
//     }
    
//     // 获取数据管理器实例
//     data_manager_ = &DataManager::getInstance(node_);

//     // 初始化参数管理器
//     param_manager_ = ParameterManager::getInstance(node_);

//     RCLCPP_DEBUG(node_->get_logger(),
//                 "RobotStatusSubOptimized initialized with DataManager");
// }

// BT::NodeStatus RobotStatusSubOptimized::tick() {
//     RCLCPP_DEBUG(node_->get_logger(), "RobotStatusSubOptimized tick called");
    
//     // 检查数据管理器是否已初始化
//     if (!data_manager_ || !data_manager_->isInitialized()) {
//         RCLCPP_ERROR(node_->get_logger(), "DataManager not initialized");
//         return BT::NodeStatus::FAILURE;
//     }
    
//     // 检查数据是否新鲜
//     if (!data_manager_->isDataFresh(2000)) {  // 2秒内的数据认为是新鲜的
//         RCLCPP_WARN(node_->get_logger(), "Data is stale, waiting for fresh data");
//         return BT::NodeStatus::FAILURE;
//     }
    
//     int min_hp{};
//     int min_bullets{};

//     bool has_hp = false;
//     bool has_bullets = false;

//     // 从其他节点或参数文件中获得最小弹药量和最低血量
//     if (config().input_ports.count("min_hp")) {
//         has_hp = getInput("min_hp", min_hp);
//     }
//     if (config().input_ports.count("min_bullets")) {
//         has_bullets = getInput("min_bullets", min_bullets);
//     }

//     if (!has_hp) {
//         min_hp = param_manager_->getRobotStatusParam<int>("min_hp");
//     }
//     if (!has_bullets) {
//         min_bullets = param_manager_->getRobotStatusParam<int>("min_bullets");
//     }

//     RCLCPP_INFO(node_->get_logger(),
//                "min_hp=%d (port:%d) min_bullets=%d (port:%d)",
//                min_hp, has_hp, min_bullets, has_bullets);

//     // 从数据管理器获取当前状态
//     const uint16_t current_hp = data_manager_->current_hp_.load();
//     const uint16_t bullets_remaining = data_manager_->bullets_remaining_.load();

//     // 检查状态
//     const bool is_status_ok = (current_hp >= min_hp) && 
//                             (bullets_remaining >= min_bullets);

//     // 设置输出端口
//     setOutput("is_status_ok", is_status_ok);

//     // 日志输出
//     if (is_status_ok) {
//         RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
//                            "机器人状态正常 (HP: %d ≥ %d, Bullets: %d ≥ %d)",
//                            current_hp, min_hp,
//                            bullets_remaining, min_bullets);
//         return BT::NodeStatus::SUCCESS;
//     }
    
//     RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
//                         "机器人状态异常 (HP: %d/%d, Bullets: %d/%d)", 
//                         current_hp, min_hp,
//                         bullets_remaining, min_bullets);
//     return BT::NodeStatus::FAILURE;
// }

// } // namespace rm_sentry_decision

// BT_REGISTER_NODES(factory) {
//     factory.registerNodeType<rm_bt_decision::RobotStatusSubOptimized>("RobotStatusSubOptimized");
// } 
