// MIT License – see LICENSE in repo root
#include <rclcpp/rclcpp.hpp>

#include "gtsam_fusion/pose_graph_backend.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<gtsam_fusion::GtsamFusionNode>());
  rclcpp::shutdown();
  return 0;
}
