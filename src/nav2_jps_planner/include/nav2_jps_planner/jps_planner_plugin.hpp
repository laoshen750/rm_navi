#ifndef NAV2_JPS_PLANNER__JPS_PLANNER_PLUGIN_HPP_
#define NAV2_JPS_PLANNER__JPS_PLANNER_PLUGIN_HPP_

#include <memory>
#include <string>

#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"   // 关键：引入正确的 LifecycleNode
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_ros/buffer.h"

#include "nav2_jps_planner/jps_planner/jps_planner.h"

namespace nav2_jps_planner {

class JPSPlannerPlugin : public nav2_core::GlobalPlanner {
public:
    JPSPlannerPlugin() = default;
    ~JPSPlannerPlugin() override = default;

    void configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
        std::string name,
        std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

    void activate() override;
    void deactivate() override;
    void cleanup() override;

    nav_msgs::msg::Path createPlan(
        const geometry_msgs::msg::PoseStamped & start,
        const geometry_msgs::msg::PoseStamped & goal) override;

private:
    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
    std::shared_ptr<tf2_ros::Buffer> tf_;
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
    nav2_costmap_2d::Costmap2D* costmap_;
    std::string global_frame_;
    std::string name_;

    std::shared_ptr<JPS::MapUtil<2>> map_util_;
    std::shared_ptr<JPS::JPSPlanner<2>> jps_planner_;

    double tolerance_ = 0.5;
    bool use_jps_ = true;
    double epsilon_ = 1.0;
};

}  // namespace nav2_jps_planner

#endif  // NAV2_JPS_PLANNER__JPS_PLANNER_PLUGIN_HPP_
