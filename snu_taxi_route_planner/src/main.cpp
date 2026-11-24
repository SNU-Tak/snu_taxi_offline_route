#include "snu_taxi_route_planner/node.hpp"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(snu_taxi::route_planner::make_route_planner_node());
  rclcpp::shutdown();
  return 0;
}
