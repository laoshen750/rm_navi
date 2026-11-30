/*
初始化ROS2
创建blackboard、rosinterface、btmanager
启动循环（tick + spin）
*/
  #include <behaviortree_cpp_v3/bt_factory.h>
  #include <rclcpp/rclcpp.hpp>

  #include "attack_strategy.hpp"
  #include "outpost_attack.hpp"
  #include "guard_fortress.hpp"


  int main(int argc, char* argv[]) {
      // 初始化 ROS2
      rclcpp::init(argc, argv);
      auto node = std::make_shared<rclcpp::Node>("bt_decision_node");

      RCLCPP_INFO(node->get_logger(), "行为树决策节点启动");

      // 创建行为树工厂
      BT::BehaviorTreeFactory factory;

      // 创建黑板
      rm_bt_decision::Blackboard bb;
      bb.set("node", node);

      // TODO: 初始化 DataManager 并连接 Blackboard
      // auto& dm = rm_sentry_decision::DataManager::getInstance(node);
      // dm.setBlackboard(bb.getBlackboard());           
       // 注册所有节点（在 rm_bt_decision 命名空间内）
      factory.registerNodeType<rm_bt_decision::CheckValueNode>("CheckValue");
      factory.registerNodeType<rm_bt_decision::LogMessageNode>("LogMessage");
      factory.registerNodeType<rm_bt_decision::ControlAutoAim>("ControlAutoAim");
      factory.registerNodeType<rm_bt_decision::AttackStrategy>("AttackStrategy");
      factory.registerNodeType<rm_bt_decision::OutpostAttack>("OutpostAttack");
      // factory.registerNodeType<GuardWithAttackNode>("GuardWithAttack");
      // ... 注册其他所有节点

      RCLCPP_INFO(node->get_logger(), "节点注册完成");

      // 获取 XML 树文件路径
      std::string package_path =
          ament_index_cpp::get_package_share_directory("rm_bt_decision");
      std::string tree_file = package_path + "/trees/main_tree.xml";

      RCLCPP_INFO(node->get_logger(), "加载行为树: %s", tree_file.c_str());

      // 从 XML 加载树
      auto tree = factory.createTreeFromFile(tree_file, bb.getBlackboard());

      RCLCPP_INFO(node->get_logger(), "行为树加载成功，开始执行");

      // 执行循环
      rclcpp::Rate rate(10);  // 10Hz
      while (rclcpp::ok()) {
          // Tick 行为树
          BT::NodeStatus status = tree.tickRoot();

          // 处理 ROS2 回调
          rclcpp::spin_some(node);

          // 可选：根据状态做一些处理
          if (status == BT::NodeStatus::SUCCESS) {
 RCLCPP_DEBUG(node->get_logger(), "行为树执行成功");
          } else if (status == BT::NodeStatus::FAILURE) {
              RCLCPP_WARN(node->get_logger(), "行为树执行失败");
          }

          rate.sleep();
      }

      RCLCPP_INFO(node->get_logger(), "行为树节点关闭");
      rclcpp::shutdown();
      return 0;
  }

