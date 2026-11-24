#pragma once

#include "snu_taxi_offline_map/model.hpp"

#include <string>
#include <vector>

namespace snu_taxi::route_planner {

  // Pure routing primitives over an OfflineMap. No ROS dependencies on
  // purpose — the node calls these and only owns the topic / messaging
  // glue.

  // Index into `map.lanes` of the lane whose centerline is closest to
  // (x, y). Returns -1 when the map has no lanes. Distance is measured to
  // the nearest line segment of each centerline polyline, not just the
  // sampled points.
  int nearest_lane_index(const offline_map::OfflineMap& map, float x, float y);

  // Same as nearest_lane_index but prefers a lane whose tangent at the
  // closest point aligns with `yaw_pref_rad` (cos > 0). Falls back to
  // pure-distance pick if no aligned candidate exists. Keeps an rviz
  // drag (which carries the user's intended heading) from landing on
  // the opposite-direction sibling lane.
  int nearest_lane_index_with_yaw(
    const offline_map::OfflineMap& map, float x, float y, float yaw_pref_rad);

  // Pick the route START lane with hysteresis ("sticky"). If `prev_route` is
  // non-empty and the ego is still within `stick_tol_m` of one of its lanes,
  // reuse the nearest such lane as the start — so a small mid-turn pose/heading
  // wobble cannot flip the whole global route to a sibling/parallel lane (which
  // caused the route to "change" on every deviation). Falls back to
  // nearest_lane_index_with_yaw when prev_route is empty or the ego has
  // genuinely left the committed route. This keeps the route STABLE while still
  // letting it EXTEND forward as the ego advances along it.
  int sticky_start_lane(
    const offline_map::OfflineMap& map, float x, float y, float yaw_pref_rad,
    const std::vector<int>& prev_route, float stick_tol_m);

  // Index of the named goal entry, or -1 if not found.
  int find_named_goal_index(
    const offline_map::OfflineMap& map, const std::string& name);

  // Shortest-distance route from start_lane_index to goal_lane_index over
  // the lane graph. Edges include:
  //   - forward (successor_ids): weight = successor lane's centerline
  //     length
  //   - lateral (left_neighbor_id / right_neighbor_id): weight = flat
  //     lane-change penalty so the planner can hop sideways instead of
  //     looping the block when the goal is one lane over.
  // Returns the inclusive chain of lane indices, or an empty vector when
  // no path exists. start == goal returns a single-element chain.
  std::vector<int> find_route(
    const offline_map::OfflineMap& map, int start_lane_index,
    int goal_lane_index);

  // Greedy forward walk from start_lane_index, taking the first listed
  // successor at each step until the accumulated centerline length covers
  // at least `min_distance_m` or no successor remains. Used as the
  // no-goal fallback. Always returns at least the start lane.
  std::vector<int> auto_forward_route(
    const offline_map::OfflineMap& map, int start_lane_index,
    double min_distance_m);

  // Continue the route PAST a goal lane by following straightest-successors
  // until the accumulated centerline length covers >= `extend_distance_m`.
  // Returns the successor chain EXCLUDING `goal_lane_index` (empty if the goal
  // lane is a dead-end). Appended after the Dijkstra chain so the published
  // route extends beyond the goal — keeps the planner's look-ahead from
  // running out of reference at the goal.
  std::vector<int> continue_route_past(
    const offline_map::OfflineMap& map, int goal_lane_index,
    double extend_distance_m);

  // Drop the chain's first lane when the ego at (x, y) has reached its end
  // (<= 2 m left) and the chain continues onto one of its successors. A
  // start pose on a junction node snaps to the connector ENDING there: the
  // route then starts with that connector behind the ego, and if the route
  // continues with a lateral run, collapse_lateral_runs joins the connector
  // to the run's target lane sideways. Dropping it after the search (not
  // re-picking the start lane) keeps the search's own choice at a fork.
  void drop_finished_start_lane(
    const offline_map::OfflineMap& map, std::vector<int>& chain, float x,
    float y);

  // Minimum distance (m) from (x,y) to the centerline of any lane in `chain`.
  // Used to tell "still on the committed route (incl. a lane-change offset)"
  // from "genuinely departed" (the only reason to abandon a committed route).
  float min_dist_to_chain(
    const offline_map::OfflineMap& map, const std::vector<int>& chain, float x,
    float y);

  // Index INTO `chain` (0..size-1) of the lane whose centerline is nearest
  // (x,y); -1 if chain is empty. Used to advance/prune/extend the committed
  // chain relative to the ego without re-searching.
  int nearest_chain_lane(
    const offline_map::OfflineMap& map, const std::vector<int>& chain, float x,
    float y);

  // Total centerline length of a lane in meters (sum of polyline segment
  // lengths). Cheap helper, exposed for callers that want to size routes
  // in distance terms.
  float lane_length(const offline_map::Lane& lane);

  // Geometry view of a route chain for stitching. A Dijkstra chain may hold
  // a run of LATERAL hops (sibling lanes side by side — lane2 → lane3 →
  // lane4 when the goal sits two lanes over). Stitching those full
  // centerlines end to end draws the route up lane2, back down to lane3's
  // start, up again: a |\|\| zigzag as long as the road (292 m on a
  // long multi-lane straight). Collapse each lateral run to its LAST lane so
  // the stitched center simply follows the target lane; the ego's own lane
  // and the ones between then show up as its siblings and the local planner
  // performs the actual move. The committed chain itself is
  // left untouched — stickiness and prune still see the ego's lane.
  std::vector<int> collapse_lateral_runs(
    const offline_map::OfflineMap& map, const std::vector<int>& chain);

  // Concatenate route lanes' centerlines into a single polyline.
  // Near-duplicate points at lane boundaries are collapsed so the
  // resulting polyline has no zero-length segments. A lane that starts
  // sideways of the previous lane's end (a collapsed lateral run after the
  // lane that fed its first lane) is eased in over ~3.4x the offset
  // instead of joined by a sideways segment.
  offline_map::Polyline2D stitch_centerline(
    const offline_map::OfflineMap& map,
    const std::vector<int>& route_lane_indices);

  // Same as stitch_centerline but follows the left (or right) sibling of
  // each route lane. Route lanes without a neighbor on the requested side
  // are skipped (best-effort — the resulting polyline may have a
  // discontinuity but never repeats points). `right_side=false` walks
  // left_neighbor_id, `true` walks right_neighbor_id (Cat 2 derived).
  // `hops` follows the neighbor chain N times (2 = neighbor-of-neighbor,
  // i.e. the ±2 lane); a missing link at ANY hop skips that route lane, so
  // the output only covers stretches where the ±hops lane REALLY exists.
  offline_map::Polyline2D stitch_neighbor_centerline(
    const offline_map::OfflineMap& map,
    const std::vector<int>& route_lane_indices, bool right_side,
    int hops = 1);

  // Cut the polyline so it ends at the nearest point to (x, y). Used to
  // land a goal-driven route at the user-clicked spot instead of the
  // goal lane's far endpoint. No-op when the polyline has < 2 points.
  void truncate_polyline_at(
    offline_map::Polyline2D& polyline, float x, float y);

}  // namespace snu_taxi::route_planner
