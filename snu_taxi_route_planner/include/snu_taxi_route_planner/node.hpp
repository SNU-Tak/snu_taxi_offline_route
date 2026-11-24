#pragma once

#include <memory>

namespace rclcpp {
  class Node;
}

namespace snu_taxi::route_planner {

  std::shared_ptr<rclcpp::Node> make_route_planner_node();

}  // namespace snu_taxi::route_planner
