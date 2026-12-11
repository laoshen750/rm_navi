#pragma once

#include <memory>
#include <string>

#include <behaviortree_cpp_v3/behavior_tree.h>
#include <behaviortree_cpp_v3/bt_factory.h>

namespace rm_bt_decision {

class BTManager
{
public:
  BTManager() = default;
  ~BTManager() = default;

  bool initialize(std::shared_ptr<BT::Blackboard> blackboard, const std::string & tree_root_dir);

  void run(double frequency_hz = 10.0);

  void tickMainExactlyOnce();
  void tickStanceExactlyOnce();

private:
  void registerNodes();
  bool loadTrees(const std::shared_ptr<BT::Blackboard> & blackboard);

  BT::BehaviorTreeFactory factory_;
  BT::Tree resource_tree_;
  BT::Tree nav_tree_;
  BT::Tree stance_tree_;

  BT::Tree * main_tree_ = nullptr;
  std::string tree_root_dir_;
};

}  // namespace Sentry_BT