#include "safe_corridor_optimizer/sfc_node.hpp"
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include "safe_corridor_optimizer/path_adapter.hpp"

namespace safe_corridor_optimizer
{

SafeCorridorNode::SafeCorridorNode(
  const rclcpp::NodeOptions & options)
: Node(
    "safe_corridor_optimizer",
    options)
{
  declareParameters();

  planner_config_ =
    loadPlannerConfig();

  optimizer_config_ =
    loadOptimizerConfig();

  // ==========================================================
  // 地图订阅
  //
  // map_server 发布的地图通常使用：
  //
  // transient_local + reliable
  //
  // 这样节点晚启动也能收到已经发布的静态地图。
  // ==========================================================

  map_sub_ =
    create_subscription<nav_msgs::msg::OccupancyGrid>(
    "map",
    rclcpp::QoS(1)
    .transient_local()
    .reliable(),
    std::bind(
      &SafeCorridorNode::mapCallback,
      this,
      std::placeholders::_1));

  // ==========================================================
  // 调试路径
  
  // MPPI 不直接订阅这个话题。
  //
  // 正式链路：
  //
  // OptimizePath Action Result
  //       ↓
  // BT Blackboard
  //       ↓
  // FollowPath
  //       ↓
  // controller_server
  //       ↓
  // MPPI
  // ==========================================================

  optimized_path_pub_ =
    create_publisher<nav_msgs::msg::Path>(
    "optimized_path",
    rclcpp::QoS(10));

  // ==========================================================
  // OptimizePath Action Server
  // ==========================================================

  action_server_ =
    rclcpp_action::create_server<OptimizePath>(
    this,

    // action名字
    "optimize_path",

    std::bind(
      &SafeCorridorNode::handleGoal,
      this,
      std::placeholders::_1,
      std::placeholders::_2),

    std::bind(
      &SafeCorridorNode::handleCancel,
      this,
      std::placeholders::_1),

    std::bind(
      &SafeCorridorNode::handleAccepted,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(
    get_logger(),
    "Safe Corridor Optimizer node started");

  RCLCPP_INFO(
    get_logger(),
    "Waiting for OccupancyGrid on topic: %s",
    map_sub_->get_topic_name());

  RCLCPP_INFO(
    get_logger(),
    "OptimizePath action server: /optimize_path");
}


// ============================================================
// Parameter declaration
// ============================================================

void SafeCorridorNode::declareParameters()
{
  // ----------------------------------------------------------
  // 机器人/地图相关
  //
  // 对应原4WIS PlannerConfig中后端仍然需要的部分。
  // ----------------------------------------------------------

  declare_parameter<double>(
    "wheelbase",
    0.68);

  declare_parameter<double>(
    "robot_length",
    1.0);

  declare_parameter<double>(
    "robot_width",
    0.62);

  declare_parameter<double>(
    "collision_clearance",
    0.0);

  declare_parameter<double>(
    "max_steer_deg",
    30.0);

  declare_parameter<int>(
    "obstacle_threshold",
    50);

  declare_parameter<bool>(
    "unknown_is_obstacle",
    true);

  // ----------------------------------------------------------
  // Path Adapter
  // ----------------------------------------------------------

  declare_parameter<bool>(
    "recompute_yaw_from_path",
    true);

  // ----------------------------------------------------------
  // Safe Corridor
  // ----------------------------------------------------------

  declare_parameter<double>(
    "backend_resample_distance",
    0.10);

  declare_parameter<double>(
    "backend_corridor_max_distance",
    1.20);

  declare_parameter<double>(
    "backend_corridor_fast_step",
    0.25);

  declare_parameter<double>(
    "backend_corridor_fine_step",
    0.05);

  declare_parameter<bool>(
    "backend_corridor_axis_aligned",
    true);

  // ----------------------------------------------------------
  // Optimization
  // ----------------------------------------------------------

  declare_parameter<int>(
    "backend_max_iterations",
    1);

  declare_parameter<int>(
    "backend_ipopt_max_iterations",
    200);

  declare_parameter<double>(
    "backend_comfort_weight",
    0.1);

  declare_parameter<double>(
    "backend_constraint_penalty",
    1000.0);

  declare_parameter<double>(
    "backend_infeasibility_tolerance",
    1.0e-6);

  declare_parameter<double>(
    "backend_max_velocity",
    1.0);

  declare_parameter<double>(
    "backend_max_acceleration",
    2.0);

  declare_parameter<double>(
    "backend_ipopt_tol",
    1.0e-4);

  // ----------------------------------------------------------
  // CasADi
  // 在yaml中覆盖。
  // ----------------------------------------------------------

  declare_parameter<std::string>(
    "backend_casadi_python",
    "python3");

  declare_parameter<std::string>(
    "backend_casadi_script",
    "");
}


// ============================================================
// Planner config
// ============================================================

PlannerConfig
SafeCorridorNode::loadPlannerConfig() const
{
  safe_corridor_optimizer::PlannerConfig config;

  config.wheelbase =
    get_parameter("wheelbase").as_double();

  config.robot_length =
    get_parameter("robot_length").as_double();

  config.robot_width =
    get_parameter("robot_width").as_double();

  config.collision_clearance =
    get_parameter(
    "collision_clearance").as_double();

  // 原项目内部使用弧度。
  config.max_steer =
    get_parameter(
    "max_steer_deg").as_double() *
    M_PI / 180.0;

  config.obstacle_threshold =
    static_cast<int>(
    get_parameter(
      "obstacle_threshold").as_int());

  config.unknown_is_obstacle =
    get_parameter(
    "unknown_is_obstacle").as_bool();

  return config;
}


// ============================================================
// Optimizer config
// ============================================================

safe_corridor_optimizer::SafeCorridorConfig SafeCorridorNode::loadOptimizerConfig() const
{
  safe_corridor_optimizer::SafeCorridorConfig config;

  config.casadi_python =
    get_parameter(
    "backend_casadi_python").as_string();

  config.casadi_script =
    get_parameter(
    "backend_casadi_script").as_string();

  config.resample_distance =
    get_parameter(
    "backend_resample_distance").as_double();

  config.corridor_max_distance =
    get_parameter(
    "backend_corridor_max_distance").as_double();

  config.corridor_fast_step =
    get_parameter(
    "backend_corridor_fast_step").as_double();

  config.corridor_fine_step =
    get_parameter(
    "backend_corridor_fine_step").as_double();

  config.corridor_axis_aligned =
    get_parameter(
    "backend_corridor_axis_aligned").as_bool();

  config.max_iterations =
    static_cast<int>(
    get_parameter(
      "backend_max_iterations").as_int());

  config.ipopt_max_iterations =
    static_cast<int>(
    get_parameter(
      "backend_ipopt_max_iterations").as_int());

  config.comfort_weight =
    get_parameter(
    "backend_comfort_weight").as_double();

  config.constraint_penalty =
    get_parameter(
    "backend_constraint_penalty").as_double();

  config.infeasibility_tolerance =
    get_parameter(
    "backend_infeasibility_tolerance").as_double();

  config.max_velocity =
    get_parameter(
    "backend_max_velocity").as_double();

  config.max_acceleration =
    get_parameter(
    "backend_max_acceleration").as_double();

  config.ipopt_tol =
    get_parameter(
    "backend_ipopt_tol").as_double();

  return config;
}


// ============================================================
// Map callback
// ============================================================

void SafeCorridorNode::mapCallback(
  const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  // ----------------------------------------------------------
  // 先在局部构造新地图。
  //
  // 这样计算 distance field 时不会长时间持有 map_mutex_。
  // ----------------------------------------------------------

  auto new_grid =
    std::make_shared<
    safe_corridor_optimizer::OccupancyGrid>(
    msg->data,

    static_cast<int>(
      msg->info.width),

    static_cast<int>(
      msg->info.height),

    msg->info.resolution,

    msg->info.origin.position.x,

    msg->info.origin.position.y,

    planner_config_.obstacle_threshold,

    planner_config_.unknown_is_obstacle);

  // ----------------------------------------------------------
  // 只在交换 shared_ptr 时加锁。
  // ----------------------------------------------------------

  {
    std::lock_guard<std::mutex> lock(
      map_mutex_);

    grid_ = std::move(new_grid);

    map_frame_ =
      msg->header.frame_id.empty() ?
      "map" :
      msg->header.frame_id;
  }

  RCLCPP_INFO(
    get_logger(),
    "Map received: %u x %u, resolution %.3f, frame=%s",
    msg->info.width,
    msg->info.height,
    msg->info.resolution,
    map_frame_.c_str());
}


// ============================================================
// Action: goal
// ============================================================

rclcpp_action::GoalResponse
SafeCorridorNode::handleGoal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const OptimizePath::Goal> goal)
{
  // ----------------------------------------------------------
  // Map 是否准备好
  // ----------------------------------------------------------

  std::string map_frame;

  {
    std::lock_guard<std::mutex> lock(
      map_mutex_);

    if (!grid_)
    {
      RCLCPP_WARN(
        get_logger(),
        "Reject OptimizePath: no map available");

      return
        rclcpp_action::GoalResponse::REJECT;
    }

    map_frame = map_frame_;
  }

  // ----------------------------------------------------------
  // Path 是否有效
  // ----------------------------------------------------------

  if (goal->input_path.poses.size() < 2)
  {
    RCLCPP_WARN(
      get_logger(),
      "Reject OptimizePath: input path has fewer than 2 poses");

    return
      rclcpp_action::GoalResponse::REJECT;
  }

  // ----------------------------------------------------------
  // Frame检查
  // SmacPlanner2D 正常情况下输出 global_frame 中的 Path，
  // 通常就是 map。
  // ----------------------------------------------------------

  const std::string path_frame =
    goal->input_path.header.frame_id;

  if (
    !path_frame.empty() &&
    !map_frame.empty() &&
    path_frame != map_frame)
  {
    RCLCPP_ERROR(
      get_logger(),
      "Reject OptimizePath: path frame '%s' != map frame '%s'",
      path_frame.c_str(),
      map_frame.c_str());

    return
      rclcpp_action::GoalResponse::REJECT;
  }

  // ----------------------------------------------------------
  // 禁止并行跑多个 IPOPT
  // ----------------------------------------------------------

  bool expected = false;

  if (!busy_.compare_exchange_strong(
      expected, true))
  {
    RCLCPP_WARN(
      get_logger(),
      "Reject OptimizePath: optimizer is already busy");

    return
      rclcpp_action::GoalResponse::REJECT;
  }

  return
    rclcpp_action::GoalResponse::
    ACCEPT_AND_EXECUTE;
}


// ============================================================
// Action: cancel
// ============================================================

rclcpp_action::CancelResponse
SafeCorridorNode::handleCancel(
  const std::shared_ptr<
    GoalHandleOptimizePath>)
{
  RCLCPP_INFO(
    get_logger(),
    "OptimizePath cancel requested");

  // ----------------------------------------------------------
  // 目前4WIS使用：
  //
  // std::system("python ...")
  //
  // 调用CasADi，因此无法真正中途打断 Python/IPOPT。
  //
  // 我们接受cancel；
  // execute() 在后端返回后会检查 is_canceling()。
  //
  // 后续工程优化才需要真正支持 solver cancel。
  // ----------------------------------------------------------

  return
    rclcpp_action::CancelResponse::ACCEPT;
}


// ============================================================
// Action: accepted
// ============================================================

void SafeCorridorNode::handleAccepted(
  const std::shared_ptr<
    GoalHandleOptimizePath> goal_handle)
{
  // ----------------------------------------------------------
  // IPOPT不能直接在ROS callback里跑。
  //
  // 否则会阻塞executor。
  //
  // 当前只允许一个任务，所以这里启动一个worker thread
  // 已经足够。
  // ----------------------------------------------------------

  std::thread(
    &SafeCorridorNode::execute,
    this,
    goal_handle).detach();
}


// ============================================================
// Action: execute
// ============================================================

void SafeCorridorNode::execute(
  const std::shared_ptr<
    GoalHandleOptimizePath> goal_handle)
{
  const auto goal =
    goal_handle->get_goal();

  auto result =
    std::make_shared<
    OptimizePath::Result>();

  auto feedback =
    std::make_shared<
    OptimizePath::Feedback>();

  // ----------------------------------------------------------
  // 保证无论函数从哪里退出，busy_ 最终都会恢复 false。
  // ----------------------------------------------------------

  struct BusyGuard
  {
    explicit BusyGuard(
      std::atomic_bool & busy)
    : busy_(busy)
    {
    }

    ~BusyGuard()
    {
      busy_.store(false);
    }

    std::atomic_bool & busy_;
  };

  BusyGuard busy_guard(busy_);

  try
  {
    // ========================================================
    //  Map snapshot
    // ========================================================

    feedback->progress = 0.05F;
    feedback->stage = "preparing";

    goal_handle->publish_feedback(
      feedback);

    std::shared_ptr<
      safe_corridor_optimizer::OccupancyGrid>
      grid_snapshot;

    {
      std::lock_guard<std::mutex> lock(
        map_mutex_);

      grid_snapshot = grid_;
    }

    if (!grid_snapshot)
    {
      result->success = false;
      result->message =
        "Map disappeared before optimization";

      goal_handle->abort(result);
      return;
    }

    // ========================================================
    // nav_msgs::Path -> vector<State>
    // ========================================================

    const bool recompute_yaw =
      get_parameter(
      "recompute_yaw_from_path").as_bool();

    auto input_states =
      PathAdapter::toStates(
      goal->input_path,
      recompute_yaw);

    if (input_states.size() < 2)
    {
      result->success = false;
      result->message =
        "Path conversion produced fewer than 2 states";

      goal_handle->abort(result);
      return;
    }

    // ========================================================
    // Safe Corridor + CasADi
    // ========================================================

    feedback->progress = 0.20F;
    feedback->stage = "optimizing";

    goal_handle->publish_feedback(
      feedback);

    RCLCPP_INFO(
      get_logger(),
      "Starting safe corridor optimization: %zu input states",
      input_states.size());

    // --------------------------------------------------------
    // 这就是真正4WIS后端入口。
    // 原项目 frontend_states 来自 Hybrid A*；
    // 现在它来自 SmacPlanner2D PathAdapter。
    // --------------------------------------------------------

    safe_corridor_optimizer:
    SafeCorridorOptimizer optimizer(
      *grid_snapshot,
      planner_config_,
      optimizer_config_);

    const auto optimizer_result =
      optimizer.optimize(
      input_states);

    // ========================================================
    // Cancel
    // ========================================================

    if (goal_handle->is_canceling())
    {
      result->success = false;
      result->message =
        "Optimization canceled";

      goal_handle->canceled(result);

      RCLCPP_INFO(
        get_logger(),
        "OptimizePath canceled");

      return;
    }

    // ========================================================
    // Check backend result
    // ========================================================

    if (!optimizer_result.stats.solve_success)
    {
      result->success = false;

      result->message =
        "Safe corridor / CasADi solver failed";

      RCLCPP_WARN(
        get_logger(),
        "Safe corridor optimization failed");

      goal_handle->abort(result);
      return;
    }

    if (optimizer_result.states.empty())
    {
      result->success = false;

      result->message =
        "Optimizer returned an empty path";

      goal_handle->abort(result);
      return;
    }

    // ========================================================
    // States -> Path
    // ========================================================

    feedback->progress = 0.90F;
    feedback->stage = "converting";

    goal_handle->publish_feedback(
      feedback);

    result->optimized_path =
      PathAdapter::toPath(
      optimizer_result.states,
      goal->input_path);

    result->success = true;

    result->message =
      "Safe corridor optimization succeeded";

    // ========================================================
    // Debug publisher
    // ========================================================

    optimized_path_pub_->publish(
      result->optimized_path);

    // ========================================================
    // Return result to BT
    // ========================================================

    feedback->progress = 1.0F;
    feedback->stage = "finished";

    goal_handle->publish_feedback(
      feedback);

    goal_handle->succeed(result);

    RCLCPP_INFO(
      get_logger(),
      "Optimization succeeded: %zu -> %zu poses, %.2f ms",
      input_states.size(),
      optimizer_result.states.size(),
      optimizer_result.stats.total_ms);
  }
  catch (const std::exception & e)
  {
    result->success = false;

    result->message =
      std::string(
      "Exception during optimization: ") +
      e.what();

    RCLCPP_ERROR(
      get_logger(),
      "%s",
      result->message.c_str());

    goal_handle->abort(result);
  }
}

}  // namespace nav2_safe_corridor_optimizer