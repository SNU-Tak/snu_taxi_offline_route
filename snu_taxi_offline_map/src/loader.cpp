#include "snu_taxi_offline_map/loader.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <stdexcept>
#include <unordered_map>

namespace {

  namespace fs = std::filesystem;

  YAML::Node require_child(
    const YAML::Node& parent, const char* key, const fs::path& source_path) {
    const auto child = parent[key];
    if (!child) {
      throw std::runtime_error(
        "Missing required key '" + std::string(key) + "' in " +
        source_path.string());
    }
    return child;
  }

  std::string read_optional_string(const YAML::Node& parent, const char* key) {
    const auto child = parent[key];
    return child ? child.as<std::string>() : std::string();
  }

  double read_optional_double(
    const YAML::Node& parent, const char* key, double fallback) {
    const auto child = parent[key];
    return child ? child.as<double>() : fallback;
  }

  std::vector<std::string> read_optional_string_list(
    const YAML::Node& parent, const char* key, const fs::path& source_path) {
    const auto child = parent[key];
    if (!child || child.IsNull()) {
      return {};
    }
    if (!child.IsSequence()) {
      throw std::runtime_error(
        "Expected '" + std::string(key) + "' to be a sequence in " +
        source_path.string());
    }
    std::vector<std::string> values;
    values.reserve(child.size());
    for (const auto& node : child) {
      values.push_back(node.as<std::string>());
    }
    return values;
  }

  bool is_path_missing(const fs::path& path) {
    return !fs::exists(path);
  }

  snu_taxi::offline_map::Point2D load_point2d(
    const YAML::Node& node, const fs::path& source_path) {
    if (!node.IsSequence() || node.size() != 2) {
      throw std::runtime_error(
        "Expected a [x, y] point in " + source_path.string());
    }
    return {node[0].as<float>(), node[1].as<float>()};
  }

  snu_taxi::offline_map::Polyline2D load_polyline2d(
    const YAML::Node& points_node, const fs::path& source_path) {
    if (!points_node.IsSequence()) {
      throw std::runtime_error(
        "Expected a point sequence in " + source_path.string());
    }

    snu_taxi::offline_map::Polyline2D polyline;
    polyline.points.reserve(points_node.size());
    for (const auto& point_node : points_node) {
      polyline.points.push_back(load_point2d(point_node, source_path));
    }
    return polyline;
  }

  std::vector<snu_taxi::offline_map::Lane> load_lanes(const fs::path& layer_path) {
    if (is_path_missing(layer_path)) {
      return {};
    }

    const auto root = YAML::LoadFile(layer_path.string());
    const auto lanes_node = require_child(root, "lanes", layer_path);
    if (!lanes_node.IsSequence()) {
      throw std::runtime_error(
        "Expected 'lanes' to be a sequence in " + layer_path.string());
    }

    std::vector<snu_taxi::offline_map::Lane> lanes;
    lanes.reserve(lanes_node.size());
    for (const auto& node : lanes_node) {
      snu_taxi::offline_map::Lane lane;
      lane.id = require_child(node, "id", layer_path).as<std::string>();
      lane.width = static_cast<float>(read_optional_double(node, "width", 0.0));
      lane.centerline =
        load_polyline2d(require_child(node, "points", layer_path), layer_path);
      lane.left_neighbor_id = read_optional_string(node, "left_neighbor_id");
      {
        const std::string type = read_optional_string(node, "lane_type");
        lane.lane_type = type.empty() ? "Driving" : type;
      }
      lane.successor_ids =
        read_optional_string_list(node, "successor_ids", layer_path);
      lanes.push_back(std::move(lane));
    }
    return lanes;
  }

  // Fill Cat 2 fields by inverting the Cat 1 left_neighbor / successor maps.
  void derive_lane_back_references(std::vector<snu_taxi::offline_map::Lane>& lanes) {
    std::unordered_map<std::string, std::size_t> index_by_id;
    index_by_id.reserve(lanes.size());
    for (std::size_t i = 0; i < lanes.size(); ++i) {
      index_by_id[lanes[i].id] = i;
    }

    for (std::size_t i = 0; i < lanes.size(); ++i) {
      const auto& lane = lanes[i];
      if (!lane.left_neighbor_id.empty()) {
        const auto it = index_by_id.find(lane.left_neighbor_id);
        if (it != index_by_id.end()) {
          lanes[it->second].right_neighbor_id = lane.id;
        }
      }
      for (const auto& succ_id : lane.successor_ids) {
        const auto it = index_by_id.find(succ_id);
        if (it != index_by_id.end()) {
          lanes[it->second].predecessor_ids.push_back(lane.id);
        }
      }
    }
  }

  std::vector<snu_taxi::offline_map::NamedGoal> load_named_goals(
    const fs::path& layer_path) {
    if (is_path_missing(layer_path)) {
      return {};
    }

    const auto root = YAML::LoadFile(layer_path.string());
    const auto goals_node = require_child(root, "named_goals", layer_path);
    if (!goals_node.IsSequence()) {
      throw std::runtime_error(
        "Expected 'named_goals' to be a sequence in " + layer_path.string());
    }

    std::vector<snu_taxi::offline_map::NamedGoal> goals;
    goals.reserve(goals_node.size());
    for (const auto& node : goals_node) {
      snu_taxi::offline_map::NamedGoal goal;
      goal.id = require_child(node, "id", layer_path).as<std::string>();
      goal.position =
        load_point2d(require_child(node, "position", layer_path), layer_path);
      goal.entry_lane_id =
        require_child(node, "entry_lane_id", layer_path).as<std::string>();
      goals.push_back(std::move(goal));
    }
    return goals;
  }

}  // namespace

namespace snu_taxi::offline_map {

  OfflineMap load_offline_map(const std::string& map_dir) {
    const fs::path dir = fs::path(map_dir).lexically_normal();
    if (!fs::is_directory(dir)) {
      throw std::runtime_error("Offline map folder not found: " + dir.string());
    }

    OfflineMap map;
    // The folder name is the map id.
    map.map_id = (dir.has_filename() ? dir : dir.parent_path()).filename();
    map.frame_id = "map";
    map.lanes = load_lanes(dir / kLanesFile);
    derive_lane_back_references(map.lanes);
    map.named_goals = load_named_goals(dir / kNamedGoalsFile);
    return map;
  }

}  // namespace snu_taxi::offline_map
