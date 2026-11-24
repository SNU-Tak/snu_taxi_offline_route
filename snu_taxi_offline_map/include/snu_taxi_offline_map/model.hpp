#pragma once

#include <string>
#include <vector>

namespace snu_taxi::offline_map {

  // Offline-map data structures: lanes and named goals. The map is parsed once
  // at load time and route_planner reads the populated struct directly.

  struct Point2D {
    float x = 0.0f;
    float y = 0.0f;
  };

  struct Polyline2D {
    std::vector<Point2D> points;
  };

  // Cat 1 fields are the irreducible record stored in YAML. Cat 2 fields are
  // derived by the loader from the Cat 1 set so consumers can read them
  // directly without re-deriving each cycle.
  //
  // Centerline ordering is the direction of travel (each lane is one-way; a
  // two-way road is two lanes). Neighbor id strings are empty when there is no adjacent
  // lane on that side.
  struct Lane {
    // Cat 1.
    std::string id;
    float width = 0.0f;
    Polyline2D centerline;
    std::string left_neighbor_id;
    std::vector<std::string> successor_ids;
    // OpenDRIVE lane type ("Driving", "Shoulder", "Parking", ...). Optional in
    // YAML (absent = Driving). Only Driving lanes are routed; the others exist
    // as neighbours (sibling candidates for the local planner).
    std::string lane_type = "Driving";
    bool routable() const { return lane_type == "Driving"; }

    // Cat 2 — populated by the loader post-pass.
    //   right_neighbor_id ⇐ inverse of other lanes' left_neighbor_id
    //   predecessor_ids   ⇐ inverse of other lanes' successor_ids
    std::string right_neighbor_id;
    std::vector<std::string> predecessor_ids;
  };

  // Cat 3 operationally meaningful goal — string id authored by humans, plus
  // the lane the vehicle should be on when approaching it.
  struct NamedGoal {
    std::string id;
    Point2D position;
    std::string entry_lane_id;
  };

  struct OfflineMap {
    std::string map_id;
    std::string frame_id;
    std::vector<Lane> lanes;
    std::vector<NamedGoal> named_goals;
  };

}  // namespace snu_taxi::offline_map
