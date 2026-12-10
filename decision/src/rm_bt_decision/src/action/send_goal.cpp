#include "rm_bt_decision/action/send_goal.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include <sstream>
#include <iomanip>
#include <utility>
#include <vector>

namespace rm_bt_decision
{
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

SendGoalAction::SendGoalAction(
    const std::string& name, 
    const BT::NodeConfiguration& config)
  : BT::StatefulActionNode(name, config) {}

BT::NodeStatus SendGoalAction::onStart()
{
    // lambda函数设置导航目标相关成员变量
    auto set_variations = [this](double x, double y){
      target_x_ = x;
      target_y_ = y;
      max_time_s_ = getInput<double>("max_time_s").value_or(30.0);
      frame_id_ = getInput<std::string>("frame_id").value_or("map");
      max_abs_coord_ = getInput<double>("max_abs_coord").value_or(50.0);
     };
     // ---------- 读端口 ----------
    auto mode_input = getInput<std::string>("mode");
    if (!mode_input) return BT::NodeStatus::FAILURE;
    const std::string mode = mode_input.value();
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    if (!node_) return BT::NodeStatus::FAILURE;
    action_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
    // 根据导航模式发布导航目标
    if(mode == "nav_mode"){
      auto blackboard = config().blackboard;
      const auto nav_mode = blackboard->get<Sentry_BT::NavMode>("current_mode");
      if(nav_mode == Sentry_BT::PATROL){
        // 姿态数组
        std::vector<std::pair<double, double>> poses;
        poses.emplace_back({2.65, 2.20});
        poses.emplace_back(3.0, 2.6);
        poses.emplace_back(5, 3.5);
        // 三个坐标随机巡逻
        auto now = std::chrono::steady_clock::now();
        bool need_switch = !cached_pose_valid_ ||
          std::chrono::duration_cast<std::chrono::seconds>(now - last_switch_).count() >= interval_sec_;
        if (need_switch) {
          // 创建一个均匀整数分布对象
          std::uniform_int_distribution<size_t> dist(0, poses.size()-1);
          cached_pose_ = poses[dist(rng_)];
          cached_pose_valid_ = true;
          last_switch_ = now;

          set_variations(cached_pose_.first, cached_pose_.second);
        }
      }else if(nav_mode == Sentry_BT::RETREAT){
        // 放入补给区坐标
        set_variations(2.65, 2.20);
      }else if(nav_mode == Sentry_BT::RESPONSE){
        // 放入前哨站坐标
        set_variations(1.5, 12.5);
      }
    }else if(mode == "manual" || mode == "mannual"){
      auto x_in = getInput<double>("x");
      auto y_in = getInput<double>("y");
      if (!x_in || !y_in) {
        RCLCPP_ERROR(node_->get_logger(), "[%s] missing x or y port", name().c_str());
        return BT::NodeStatus::FAILURE;
      }
      set_variations(x_in.value(), y_in.value());
    } else if (mode == "nav_goal") {
      const auto goal = config().blackboard->get<Sentry_BT::Point2D>("nav_goal");
      set_variations(goal.x, goal.y);
    } else {
      return BT::NodeStatus::FAILURE;
    }
    
    // ----------- 检查action server ------
    if (!action_client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_ERROR(node_->get_logger(),
        "[%s] navigate_to_pose action server not available", name().c_str());
      return BT::NodeStatus::FAILURE;
    }

    // 构造目标
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = frame_id_;
    goal.pose.header.stamp = node_->now();
    goal.pose.pose.position.x = target_x_;
    goal.pose.pose.position.y = target_y_;
    goal.pose.pose.position.z = 0.0;
    goal.pose.pose.orientation.w = 1.0;   // 默认朝向

    // 重置共享状态，递增 generation
    std::uint64_t gen = 0;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      ++generation_;
      gen = generation_;
      goal_handle_.reset();
      goal_accepted_ = false;
      goal_finished_ = false;
      result_code_ = rclcpp_action::ResultCode::UNKNOWN;
    }

    // 注册回调,捕获generation
    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

    options.goal_response_callback =
      [this, gen](const GoalHandleNav::SharedPtr & goal_handle) {
        std::lock_guard<std::mutex> lk(mutex_);
        if (gen != generation_) {
          return;  // 其他线程改了数据
        }
        if (!goal_handle) {
          // 目标被拒绝：直接标记完成，onRunning 会返回 FAILURE
          goal_accepted_ = false;
          goal_finished_ = true;
          result_code_ = rclcpp_action::ResultCode::ABORTED;
          return;
        }
        goal_handle_ = goal_handle;
        goal_accepted_ = true;
      };

    options.result_callback =
      [this, gen](const GoalHandleNav::WrappedResult & result) {
        std::lock_guard<std::mutex> lk(mutex_);
        if (gen != generation_) {
          return; 
        }
        goal_finished_ = true;
        result_code_ = result.code;
      };

    // 记录起点，发送目标
    start_time_ = std::chrono::steady_clock::now();
    action_client_->async_send_goal(goal, options);

    RCLCPP_INFO(node_->get_logger(),
      "[%s] navigating to (%f, %f) in %s, timeout %.1fs",
      name().c_str(), target_x_, target_y_, frame_id_.c_str(), max_time_s_);

    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SendGoalAction::onRunning()
{
    // 超时检查
    const auto now = std::chrono::steady_clock::now();
    const double elapsed =
      std::chrono::duration<double>(now - start_time_).count();
    if (elapsed > max_time_s_) {
      RCLCPP_WARN(node_->get_logger(),
        "[%s] timeout after %.2fs (max %.1fs)", name().c_str(), elapsed, max_time_s_);
      cancelCurrentGoal();
      return BT::NodeStatus::FAILURE;
    }

    // 检查导航结果
     std::lock_guard<std::mutex> lk(mutex_);
    if (goal_finished_) {
      if (result_code_ == rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_INFO(node_->get_logger(),
          "[%s] reached goal in %.2fs", name().c_str(), elapsed);
        return BT::NodeStatus::SUCCESS;
      }
      RCLCPP_WARN(node_->get_logger(),
        "[%s] navigation failed (code=%d)", name().c_str(),
        static_cast<int>(result_code_));
      return BT::NodeStatus::FAILURE;
    }

    // 执行中或等待goal response
    return BT::NodeStatus::RUNNING;
}

void SendGoalAction::onHalted()
{
    cancelCurrentGoal();
    std::lock_guard<std::mutex> lk(mutex_);
    ++generation_;          // 让之后的迟到回调失效
    goal_handle_.reset();
    goal_accepted_ = false;
    goal_finished_ = false;
    result_code_ = rclcpp_action::ResultCode::UNKNOWN;
    RCLCPP_WARN(node_->get_logger(), "[%s] halted, goal cancelled", name().c_str());
}

void SendGoalAction::cancelCurrentGoal(){
     GoalHandleNav::SharedPtr handle;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (!goal_handle_ || !goal_accepted_ || goal_finished_) {
        return;
      }
      handle = goal_handle_;
    }
    action_client_->async_cancel_goal(handle);
}

} // namespace rm_bt_decision

// 需要在bt_manager中注册
