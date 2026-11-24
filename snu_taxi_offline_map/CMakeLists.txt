cmake_minimum_required(VERSION 3.18)
project(snu_taxi_offline_map LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(snu_taxi_offline_map SHARED
  src/loader.cpp)

target_include_directories(snu_taxi_offline_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(snu_taxi_offline_map yaml-cpp)

install(
  TARGETS snu_taxi_offline_map
  EXPORT export_offline_map
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)

install(
  DIRECTORY include/
  DESTINATION include
  FILES_MATCHING PATTERN "*.hpp")

install(
  DIRECTORY assets/
  DESTINATION share/${PROJECT_NAME}/assets)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config)

install(
  PROGRAMS
    scripts/export_offline_map.py
    scripts/inspect_map_point.py
    scripts/visualize_offline_map.py
  DESTINATION lib/${PROJECT_NAME})

ament_export_targets(export_offline_map HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(snu_taxi_offline_map)
ament_export_dependencies(yaml-cpp)

ament_package()
