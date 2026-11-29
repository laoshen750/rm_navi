#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "safe_corridor_optimizer/sfc_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<
    safe_corridor_optimizer::SafeCorridorNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();

  return 0;
}