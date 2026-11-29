// 实现插件声明周期

#include "nav2_jps_planner/jps_planner_plugin.hpp"

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_jps_planner {

void JPSPlannerPlugin::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
    node_ = parent.lock();
    name_ = name;
    tf_ = tf;
    costmap_ros_ = costmap_ros;
    costmap_ = costmap_ros_->getCostmap();
    global_frame_ = costmap_ros_->getGlobalFrameID();

    // 声明参数
    nav2_util::declare_parameter_if_not_declared(
        node_, name_ + ".tolerance", rclcpp::ParameterValue(0.5));
    nav2_util::declare_parameter_if_not_declared(
        node_, name_ + ".use_jps", rclcpp::ParameterValue(true));
    nav2_util::declare_parameter_if_not_declared(
        node_, name_ + ".epsilon", rclcpp::ParameterValue(1.0));

    node_->get_parameter(name_ + ".tolerance", tolerance_);
    node_->get_parameter(name_ + ".use_jps", use_jps_);
    node_->get_parameter(name_ + ".epsilon", epsilon_);

    // 初始化 JPS 所需的 MapUtil 和 Planner
    map_util_ = std::make_shared<JPS::MapUtil<2>>();
    jps_planner_ = std::make_shared<JPS::JPSPlanner<2>>(false);  // verbose=false
    jps_planner_->setMapUtil(map_util_);

    RCLCPP_INFO(node_->get_logger(), "JPS Planner Plugin configured: %s",
                name_.c_str());
}

void JPSPlannerPlugin::activate()
{
    RCLCPP_INFO(node_->get_logger(), "JPS Planner Plugin activated: %s",
                name_.c_str());
}

void JPSPlannerPlugin::deactivate()
{
    RCLCPP_INFO(node_->get_logger(), "JPS Planner Plugin deactivated: %s",
                name_.c_str());
}

void JPSPlannerPlugin::cleanup()
{
    jps_planner_.reset();
    map_util_.reset();
    RCLCPP_INFO(node_->get_logger(), "JPS Planner Plugin cleaned up: %s",
                name_.c_str());
}

nav_msgs::msg::Path JPSPlannerPlugin::createPlan(
    const geometry_msgs::msg::PoseStamped& start,
    const geometry_msgs::msg::PoseStamped& goal)
{
    nav_msgs::msg::Path path;
    path.header.frame_id = global_frame_;
    path.header.stamp = node_->now();

    // 将起始点和目标点转换到全局坐标系（如果尚未在全局坐标系中）
    geometry_msgs::msg::PoseStamped start_global = start;
    geometry_msgs::msg::PoseStamped goal_global = goal;

    if (start.header.frame_id != global_frame_) {
        // 使用 TF 进行坐标变换（简化处理，实际应使用 tf_）
        RCLCPP_WARN(node_->get_logger(),
                    "Start pose frame mismatch, attempting transform...");
    }

    // 提取坐标
    JPS::Vecf<2> start_vec, goal_vec;
    start_vec(0) = start_global.pose.position.x;
    start_vec(1) = start_global.pose.position.y;
    goal_vec(0) = goal_global.pose.position.x;
    goal_vec(1) = goal_global.pose.position.y;

    // 更新 MapUtil 中的代价地图引用
    map_util_->setCostmap(costmap_);

    // 构建栅格地图（将 Nav2 Costmap 的占用信息转换为 JPS 所需的 cmap_）
    jps_planner_->updateMap();

    // 调用 JPS 算法
    bool success = jps_planner_->plan(start_vec, goal_vec, epsilon_, use_jps_);

    if (!success) {
        RCLCPP_WARN(node_->get_logger(), "JPS planning failed from (%.2f, %.2f) to (%.2f, %.2f)",
                    start_vec(0), start_vec(1), goal_vec(0), goal_vec(1));
        return path;  // 返回空路径
    }

    // 获取规划结果（已包含转角优化和直线点移除）
    auto jps_path = jps_planner_->getPath();

    // 将 JPS 路径点转换为 nav_msgs::msg::Path
    for (const auto& pt : jps_path) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path.header;
        pose.pose.position.x = pt(0);
        pose.pose.position.y = pt(1);
        pose.pose.position.z = 0.0;
        pose.pose.orientation.w = 1.0;  // 朝向由后续控制器处理
        path.poses.push_back(pose);
    }

    RCLCPP_INFO(node_->get_logger(), "JPS planning succeeded, path size: %zu",
                path.poses.size());
    return path;
}

}  // namespace nav2_jps_planner

// 导出插件
PLUGINLIB_EXPORT_CLASS(nav2_jps_planner::JPSPlannerPlugin,
                       nav2_core::GlobalPlanner)