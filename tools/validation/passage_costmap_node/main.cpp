#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  std::string name=argv[1];
  auto node=std::make_shared<nav2_costmap_2d::Costmap2DROS>(name, "", name);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface()); executor.spin();
  rclcpp::shutdown();
}
