#pragma once

#include "snu_taxi_offline_map/model.hpp"

#include <string>

namespace snu_taxi::offline_map {

  // One map folder (snu_taxi_offline_map/assets/<map>/, installed to
  // share/snu_taxi_offline_map/assets). Every layer sits at a fixed path inside it and a
  // missing file means the layer is absent; there is no manifest.
  inline constexpr const char* kLanesFile = "lanes/graph.yaml";
  inline constexpr const char* kNamedGoalsFile = "goals/named.yaml";

  // Loads every layer present under map_dir; throws if the folder is missing.
  // map_id is the folder name, frame_id is "map".
  OfflineMap load_offline_map(const std::string& map_dir);

}  // namespace snu_taxi::offline_map
