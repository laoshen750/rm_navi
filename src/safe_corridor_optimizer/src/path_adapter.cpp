#include "safe_corridor_optimizer/path_adapter.hpp"
#include <cmath>
#include <cstddef>

namespace safe_corridor_optimizer
{
std::vector<safe_corridor_optimizer::State> PathAdapter::toStates(
  const nav_msgs::msg::Path & path,
  bool recompute_yaw)
{
  using safe_corridor_optimizer::State;

  std::vector<State> states;

  // 没有路径点，直接返回空数组。
  if (path.poses.empty()) {
    return states;
  }

  states.reserve(path.poses.size());

  for (const auto & pose_stamped : path.poses)
  {
    State state;

    state.x = pose_stamped.pose.position.x;
    state.y = pose_stamped.pose.position.y;

    // yaw 后面统一处理。
    state.yaw = 0.0;

    states.push_back(state);
  }

  if (states.size() == 1)
  {
    const auto & q = path.poses.front().pose.orientation;

    if (quaternionValid(q)) {
      states.front().yaw = quaternionToYaw(q);
    }

    return states;
  }

  if (recompute_yaw)
  {
    for (std::size_t i = 0; i + 1 < states.size(); ++i)
    {
      const double dx =
        states[i + 1].x - states[i].x;

      const double dy =
        states[i + 1].y - states[i].y;

      // 避免连续重复点造成 atan2(0, 0)。
      if (std::hypot(dx, dy) > 1.0e-9)
      {
        states[i].yaw = std::atan2(dy, dx);
      }
      else if (i > 0)
      {
        // 如果当前点和下一个点重合，
        // 沿用前一个点方向。
        states[i].yaw = states[i - 1].yaw;
      }
    }

    const auto & final_q =
      path.poses.back().pose.orientation;

    if (quaternionValid(final_q))
    {
      states.back().yaw =
        quaternionToYaw(final_q);
    }
    else
    {
      states.back().yaw =
        states[states.size() - 2].yaw;
    }
  }
  else
  {
    for (std::size_t i = 0; i < states.size(); ++i)
    {
      const auto & q =
        path.poses[i].pose.orientation;

      if (quaternionValid(q))
      {
        states[i].yaw =
          quaternionToYaw(q);
      }
      else if (i > 0)
      {
        states[i].yaw =
          states[i - 1].yaw;
      }
    }
  }

  return states;
}


nav_msgs::msg::Path PathAdapter::toPath(
  const std::vector<State> & states,
  const nav_msgs::msg::Path & reference_path)
{
  nav_msgs::msg::Path output;

  output.header = reference_path.header;

  output.poses.reserve(states.size());

  for (const auto & state : states)
  {
    geometry_msgs::msg::PoseStamped pose;

    pose.header = output.header;

    pose.pose.position.x = state.x;
    pose.pose.position.y = state.y;
    pose.pose.position.z = 0.0;

    pose.pose.orientation =
      yawToQuaternion(state.yaw);

    output.poses.push_back(std::move(pose));
  }

  return output;
}

geometry_msgs::msg::Quaternion
PathAdapter::yawToQuaternion(double yaw)
{
  geometry_msgs::msg::Quaternion q;

  // 二维旋转对应绕 Z 轴旋转。
  const double half_yaw = yaw * 0.5;

  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(half_yaw);
  q.w = std::cos(half_yaw);

  return q;
}

double
PathAdapter::quaternionToYaw(
  const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp =
    2.0 * (q.w * q.z + q.x * q.y);

  const double cosy_cosp =
    1.0 - 2.0 * (q.y * q.y + q.z * q.z);

  return std::atan2(
    siny_cosp,
    cosy_cosp);
}


bool
PathAdapter::quaternionValid(
  const geometry_msgs::msg::Quaternion & q)
{
  const double norm2 =
    q.x * q.x +
    q.y * q.y +
    q.z * q.z +
    q.w * q.w;

  // ROS消息默认全零 quaternion 是无效的。
  return norm2 > 1.0e-12;
}

}  // namespace nav2_safe_corridor_optimizer