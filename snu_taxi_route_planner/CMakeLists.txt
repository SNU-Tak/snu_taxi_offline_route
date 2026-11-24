cmake_minimum_required(VERSION 3.18)
project(snu_taxi_route_planner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(snu_taxi_interfaces REQUIRED)
find_package(snu_taxi_offline_map REQUIRED)

add_executable(
  route_planner_node
  src/main.cpp
  src/node.cpp
  src/routing.cpp)

target_include_directories(route_planner_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)

ament_target_dependencies(
  route_planner_node
  rclcpp
  nav_msgs
  visualization_msgs
  snu_taxi_interfaces
  snu_taxi_offline_map)

install(
  TARGETS route_planner_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(
  PROGRAMS scripts/rviz_goal_adapter.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(routing_test test/routing_test.cpp src/routing.cpp)
  target_include_directories(routing_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(routing_test snu_taxi_offline_map)
endif()

ament_package()
