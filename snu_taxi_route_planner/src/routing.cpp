#include "snu_taxi_route_planner/routing.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>

namespace snu_taxi::route_planner {

  namespace {

    using offline_map::Lane;
    using offline_map::OfflineMap;
    using offline_map::Point2D;

    // Squared distance from point p to the line segment [a, b].
    float point_segment_dist2(Point2D p, Point2D a, Point2D b) {
      const float abx = b.x - a.x;
      const float aby = b.y - a.y;
      const float ab2 = abx * abx + aby * aby;
      if (ab2 < 1e-12f) {
        const float dx = p.x - a.x;
        const float dy = p.y - a.y;
        return dx * dx + dy * dy;
      }
      const float apx = p.x - a.x;
      const float apy = p.y - a.y;
      float t = (apx * abx + apy * aby) / ab2;
      t = std::clamp(t, 0.0f, 1.0f);
      const float cx = a.x + t * abx;
      const float cy = a.y + t * aby;
      const float dx = p.x - cx;
      const float dy = p.y - cy;
      return dx * dx + dy * dy;
    }

    // Min distance squared from p to any segment of the polyline.
    float lane_dist2_to_point(const Lane& lane, Point2D p) {
      const auto& pts = lane.centerline.points;
      if (pts.empty()) {
        return std::numeric_limits<float>::infinity();
      }
      if (pts.size() == 1) {
        const float dx = p.x - pts[0].x;
        const float dy = p.y - pts[0].y;
        return dx * dx + dy * dy;
      }
      float best = std::numeric_limits<float>::infinity();
      for (std::size_t i = 1; i < pts.size(); ++i) {
        const float d2 = point_segment_dist2(p, pts[i - 1], pts[i]);
        if (d2 < best) {
          best = d2;
        }
      }
      return best;
    }

    std::unordered_map<std::string, int> build_lane_index(
      const OfflineMap& map) {
      std::unordered_map<std::string, int> idx;
      idx.reserve(map.lanes.size());
      for (int i = 0; i < (int)map.lanes.size(); ++i) {
        idx.emplace(map.lanes[i].id, i);
      }
      return idx;
    }

    // Direction vector at the last segment of the centerline. Unit length;
    // falls back to (1, 0) for degenerate inputs.
    std::pair<float, float> lane_exit_direction(const offline_map::Lane& lane) {
      const auto& pts = lane.centerline.points;
      if (pts.size() < 2) {
        return {1.0f, 0.0f};
      }
      const float dx = pts.back().x - pts[pts.size() - 2].x;
      const float dy = pts.back().y - pts[pts.size() - 2].y;
      const float n = std::sqrt(dx * dx + dy * dy);
      if (n < 1e-6f) {
        return {1.0f, 0.0f};
      }
      return {dx / n, dy / n};
    }

    // Same idea at the first segment.
    std::pair<float, float> lane_entry_direction(
      const offline_map::Lane& lane) {
      const auto& pts = lane.centerline.points;
      if (pts.size() < 2) {
        return {1.0f, 0.0f};
      }
      const float dx = pts[1].x - pts[0].x;
      const float dy = pts[1].y - pts[0].y;
      const float n = std::sqrt(dx * dx + dy * dy);
      if (n < 1e-6f) {
        return {1.0f, 0.0f};
      }
      return {dx / n, dy / n};
    }

    // Among the successors of `cur`, return the index of the one whose
    // entry direction best continues `cur`'s exit direction (highest cos
    // similarity). At a junction this picks the straight branch over a
    // turn, which gives a stable forward auto-route across reroutes.
    // Returns -1 if no valid successor.
    int pick_straight_successor(
      const OfflineMap& map, int cur_idx,
      const std::unordered_map<std::string, int>& index_by_id) {
      const auto& cur = map.lanes[cur_idx];
      if (cur.successor_ids.empty()) {
        return -1;
      }
      const auto [cdx, cdy] = lane_exit_direction(cur);
      int best = -1;
      float best_score = -2.0f;
      for (const auto& sid : cur.successor_ids) {
        const auto it = index_by_id.find(sid);
        if (it == index_by_id.end()) {
          continue;
        }
        const auto [ndx, ndy] = lane_entry_direction(map.lanes[it->second]);
        const float score = cdx * ndx + cdy * ndy;  // cos(angle)
        if (score > best_score) {
          best_score = score;
          best = it->second;
        }
      }
      return best;
    }

  }  // namespace

  float lane_length(const Lane& lane) {
    const auto& pts = lane.centerline.points;
    if (pts.size() < 2) {
      return 0.0f;
    }
    float total = 0.0f;
    for (std::size_t i = 1; i < pts.size(); ++i) {
      const float dx = pts[i].x - pts[i - 1].x;
      const float dy = pts[i].y - pts[i - 1].y;
      total += std::sqrt(dx * dx + dy * dy);
    }
    return total;
  }

  int nearest_lane_index(const OfflineMap& map, float x, float y) {
    if (map.lanes.empty()) {
      return -1;
    }
    const Point2D p {x, y};
    int best = -1;
    float best_d2 = std::numeric_limits<float>::infinity();
    for (int i = 0; i < (int)map.lanes.size(); ++i) {
      if (!map.lanes[i].routable()) {
        continue;  // shoulder / parking: neighbours only, never a route lane
      }
      const float d2 = lane_dist2_to_point(map.lanes[i], p);
      if (d2 < best_d2) {
        best_d2 = d2;
        best = i;
      }
    }
    return best;
  }

  int nearest_lane_index_with_yaw(
    const OfflineMap& map, float x, float y, float yaw_pref_rad) {
    if (map.lanes.empty()) {
      return -1;
    }
    const Point2D p {x, y};
    const float ux = std::cos(yaw_pref_rad);
    const float uy = std::sin(yaw_pref_rad);

    int best_aligned = -1;
    float best_aligned_d2 = std::numeric_limits<float>::infinity();
    int best_any = -1;
    float best_any_d2 = std::numeric_limits<float>::infinity();

    for (int i = 0; i < (int)map.lanes.size(); ++i) {
      const auto& lane = map.lanes[i];
      if (!lane.routable()) {
        continue;  // shoulder / parking: neighbours only, never a route lane
      }
      const float d2 = lane_dist2_to_point(lane, p);
      if (d2 < best_any_d2) {
        best_any_d2 = d2;
        best_any = i;
      }
      // Tangent at the polyline point closest to (x, y).
      const auto& pts = lane.centerline.points;
      if (pts.size() < 2) {
        continue;
      }
      int near_idx = 0;
      float near_d2 = std::numeric_limits<float>::infinity();
      for (int j = 0; j < (int)pts.size(); ++j) {
        const float dx = pts[j].x - x;
        const float dy = pts[j].y - y;
        const float jd2 = dx * dx + dy * dy;
        if (jd2 < near_d2) {
          near_d2 = jd2;
          near_idx = j;
        }
      }
      const int a = std::max(0, near_idx - 1);
      const int b = std::min((int)pts.size() - 1, near_idx + 1);
      if (a == b) {
        continue;
      }
      const float tx = pts[b].x - pts[a].x;
      const float ty = pts[b].y - pts[a].y;
      const float tn = std::sqrt(tx * tx + ty * ty);
      if (tn < 1e-6f) {
        continue;
      }
      const float alignment = (ux * tx + uy * ty) / tn;
      if (alignment > 0.0f && d2 < best_aligned_d2) {
        best_aligned_d2 = d2;
        best_aligned = i;
      }
    }
    return (best_aligned >= 0) ? best_aligned : best_any;
  }

  int sticky_start_lane(
    const OfflineMap& map, float x, float y, float yaw_pref_rad,
    const std::vector<int>& prev_route, float stick_tol_m) {
    const int fresh = nearest_lane_index_with_yaw(map, x, y, yaw_pref_rad);
    if (prev_route.empty()) {
      return fresh;
    }
    // Nearest lane ON the previously committed route.
    const Point2D p {x, y};
    int best = -1;
    float best_d2 = std::numeric_limits<float>::infinity();
    for (int li : prev_route) {
      if (li < 0 || li >= (int)map.lanes.size()) {
        continue;
      }
      const float d2 = lane_dist2_to_point(map.lanes[li], p);
      if (d2 < best_d2) {
        best_d2 = d2;
        best = li;
      }
    }
    // Still hugging the committed route → keep the start ON it (no flip). Only
    // re-snap to the fresh nearest-yaw pick once the ego is genuinely off route.
    if (best >= 0 && best_d2 <= stick_tol_m * stick_tol_m) {
      return best;
    }
    return fresh;
  }

  int find_named_goal_index(const OfflineMap& map, const std::string& name) {
    for (int i = 0; i < (int)map.named_goals.size(); ++i) {
      if (map.named_goals[i].id == name) {
        return i;
      }
    }
    return -1;
  }

  std::vector<int> find_route(
    const OfflineMap& map, int start_lane_index, int goal_lane_index) {
    if (
      start_lane_index < 0 || goal_lane_index < 0 ||
      start_lane_index >= (int)map.lanes.size() ||
      goal_lane_index >= (int)map.lanes.size()) {
      return {};
    }
    if (start_lane_index == goal_lane_index) {
      return {start_lane_index};
    }

    const auto index_by_id = build_lane_index(map);
    const int n = (int)map.lanes.size();

    // Dijkstra over the successor graph. Edge weight u -> v is
    // length(v) — the lane you enter and traverse next. Sum of weights
    // along a path equals the actual centerline distance traveled
    // (excluding the start lane's length, which is the same constant
    // across all routes from this start, so it doesn't affect ordering).
    std::vector<float> dist(n, std::numeric_limits<float>::infinity());
    std::vector<int> parent(n, -1);
    dist[start_lane_index] = 0.0f;

    using Entry = std::pair<float, int>;  // (cost, lane index)
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> pq;
    pq.emplace(0.0f, start_lane_index);

    // Flat penalty for a lateral lane change. The physical lane change
    // itself is executed by the local planner; this cost just
    // expresses "lane-changing is permissible but not free" so the
    // planner doesn't prefer it spuriously over a short forward chain.
    // 15 m is roughly the longitudinal distance a typical lane change
    // covers at urban speeds.
    constexpr float kLaneChangePenaltyM = 15.0f;

    auto relax = [&](int v, float new_cost, int u) {
      if (new_cost < dist[v]) {
        dist[v] = new_cost;
        parent[v] = u;
        pq.emplace(new_cost, v);
      }
    };

    while (!pq.empty()) {
      const auto [cost, u] = pq.top();
      pq.pop();
      if (cost > dist[u]) {
        continue;  // stale entry, a better one was already settled
      }
      if (u == goal_lane_index) {
        break;
      }
      // Forward edges: enter and traverse the successor lane.
      for (const auto& succ_id : map.lanes[u].successor_ids) {
        const auto it = index_by_id.find(succ_id);
        if (it == index_by_id.end()) {
          continue;
        }
        const int v = it->second;
        if (!map.lanes[v].routable()) {
          continue;
        }
        relax(v, cost + lane_length(map.lanes[v]), u);
      }
      // Lateral edges: hop to a sibling lane.
      for (const auto& sib_id :
           {map.lanes[u].left_neighbor_id, map.lanes[u].right_neighbor_id}) {
        if (sib_id.empty()) {
          continue;
        }
        const auto it = index_by_id.find(sib_id);
        if (it == index_by_id.end()) {
          continue;
        }
        if (!map.lanes[it->second].routable()) {
          continue;  // no lane change onto a shoulder / parking lane
        }
        relax(it->second, cost + kLaneChangePenaltyM, u);
      }
    }

    if (std::isinf(dist[goal_lane_index])) {
      return {};
    }
    std::vector<int> path;
    for (int cur = goal_lane_index; cur != -1; cur = parent[cur]) {
      path.push_back(cur);
    }
    std::reverse(path.begin(), path.end());
    return path;
  }

  namespace {

    // Append polyline points to `out`, skipping a point if it is
    // effectively identical to out's last point (boundary de-dup).
    void append_dedup(
      offline_map::Polyline2D& out, const offline_map::Polyline2D& src) {
      for (const auto& p : src.points) {
        if (!out.points.empty()) {
          const auto& last = out.points.back();
          if (
            std::abs(last.x - p.x) < 1e-3f && std::abs(last.y - p.y) < 1e-3f) {
            continue;
          }
        }
        out.points.push_back(p);
      }
    }

    // A lane start this far sideways of the stitched end is a jump, not a
    // successor join (those meet end to start, ~1 m apart along-track).
    constexpr float kJumpLateralTolM = 1.0f;
    // Transition length per metre of sideways offset. Heading peaks at
    // atan(pi / (2 k)) ~ 25 deg, under the turn test (35 deg in 30 m, see routing_test),
    // and the tightest radius is 2 k^2 / pi^2 ~ 2.3x the offset, so lateral offsets
    // from this center by up to that much stay loop-free.
    constexpr float kTransitionLengthPerOffsetM = 3.4f;
    // A start lane with no more than this left past the ego is finished.
    constexpr float kFinishedLaneTolM = 2.0f;
    constexpr float kPi = 3.14159265f;

    // Unit left normal of the polyline at vertex i (central difference).
    Point2D left_normal_at(const std::vector<Point2D>& pts, std::size_t i) {
      const std::size_t a = (i == 0) ? 0 : i - 1;
      const std::size_t b = std::min(pts.size() - 1, i + 1);
      const float tx = pts[b].x - pts[a].x;
      const float ty = pts[b].y - pts[a].y;
      const float n = std::sqrt(tx * tx + ty * ty);
      if (n < 1e-6f) {
        return {0.0f, 1.0f};
      }
      return {-ty / n, tx / n};
    }

    // Append `src`, easing in from a sideways offset of out's last point.
    // A collapsed lateral run (see collapse_lateral_runs) leaves the target
    // lane next to the lane the previous one fed into; joining them with a
    // straight segment is a near-90 deg kink that lateral offsets turn into loops
    // and reads as a sharp turn. Instead the first part of `src` is shifted
    // by the offset and eased back onto it (raised cosine). A `src` shorter
    // than the transition ends still offset; the next lane eases the rest.
    void append_with_lateral_transition(
      offline_map::Polyline2D& out, const offline_map::Polyline2D& src) {
      const auto& pts = src.points;
      if (out.points.empty() || pts.size() < 2) {
        append_dedup(out, src);
        return;
      }
      const Point2D end = out.points.back();
      const Point2D n0 = left_normal_at(pts, 0);
      const float lateral =
        (end.x - pts[0].x) * n0.x + (end.y - pts[0].y) * n0.y;
      if (std::abs(lateral) <= kJumpLateralTolM) {
        append_dedup(out, src);
        return;
      }
      const float length = kTransitionLengthPerOffsetM * std::abs(lateral);
      offline_map::Polyline2D eased;
      eased.points.reserve(pts.size());
      float s = 0.0f;
      for (std::size_t i = 0; i < pts.size(); ++i) {
        if (i > 0) {
          s += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
        }
        Point2D p = pts[i];
        if (s < length) {
          const float w = 0.5f * (1.0f + std::cos(kPi * s / length));
          const Point2D n = left_normal_at(pts, i);
          p.x += n.x * lateral * w;
          p.y += n.y * lateral * w;
        }
        eased.points.push_back(p);
      }
      append_dedup(out, eased);
    }

    // Arc length left on `lane` beyond the centerline point nearest to p.
    float remaining_length(const Lane& lane, Point2D p) {
      const auto& pts = lane.centerline.points;
      if (pts.size() < 2) {
        return 0.0f;
      }
      std::size_t best_seg = 1;
      float best_t = 0.0f;
      float best_d2 = std::numeric_limits<float>::infinity();
      for (std::size_t i = 1; i < pts.size(); ++i) {
        const float abx = pts[i].x - pts[i - 1].x;
        const float aby = pts[i].y - pts[i - 1].y;
        const float ab2 = abx * abx + aby * aby;
        float t = 0.0f;
        if (ab2 > 1e-12f) {
          t = ((p.x - pts[i - 1].x) * abx + (p.y - pts[i - 1].y) * aby) / ab2;
          t = std::clamp(t, 0.0f, 1.0f);
        }
        const float dx = pts[i - 1].x + t * abx - p.x;
        const float dy = pts[i - 1].y + t * aby - p.y;
        const float d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
          best_d2 = d2;
          best_seg = i;
          best_t = t;
        }
      }
      float rem = (1.0f - best_t) *
        std::hypot(pts[best_seg].x - pts[best_seg - 1].x,
                   pts[best_seg].y - pts[best_seg - 1].y);
      for (std::size_t i = best_seg + 1; i < pts.size(); ++i) {
        rem += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
      }
      return rem;
    }

  }  // namespace

  void drop_finished_start_lane(
    const OfflineMap& map, std::vector<int>& chain, float x, float y) {
    if (chain.size() < 2) {
      return;
    }
    const auto& start = map.lanes[chain[0]];
    const std::string& next_id = map.lanes[chain[1]].id;
    const bool forward =
      std::find(
        start.successor_ids.begin(), start.successor_ids.end(), next_id) !=
      start.successor_ids.end();
    if (forward && remaining_length(start, {x, y}) <= kFinishedLaneTolM) {
      chain.erase(chain.begin());
    }
  }

  std::vector<int> collapse_lateral_runs(
    const OfflineMap& map, const std::vector<int>& chain) {
    std::vector<int> out;
    out.reserve(chain.size());
    for (int idx : chain) {
      if (idx < 0 || idx >= (int)map.lanes.size()) {
        continue;
      }
      if (!out.empty()) {
        const auto& prev = map.lanes[out.back()];
        const std::string& id = map.lanes[idx].id;
        if (id == prev.left_neighbor_id || id == prev.right_neighbor_id) {
          out.back() = idx;  // sideways hop: the run ends on this lane
          continue;
        }
      }
      out.push_back(idx);
    }
    return out;
  }

  offline_map::Polyline2D stitch_centerline(
    const OfflineMap& map, const std::vector<int>& route_lane_indices) {
    offline_map::Polyline2D out;
    for (int idx : route_lane_indices) {
      if (idx < 0 || idx >= (int)map.lanes.size()) {
        continue;
      }
      append_with_lateral_transition(out, map.lanes[idx].centerline);
    }
    return out;
  }

  offline_map::Polyline2D stitch_neighbor_centerline(
    const OfflineMap& map, const std::vector<int>& route_lane_indices,
    bool right_side, int hops) {
    offline_map::Polyline2D out;
    if (route_lane_indices.empty() || hops < 1) {
      return out;
    }
    const auto index_by_id = build_lane_index(map);
    for (int idx : route_lane_indices) {
      if (idx < 0 || idx >= (int)map.lanes.size()) {
        continue;
      }
      // Follow the neighbor chain `hops` times; skip THIS route lane if any
      // hop is missing (that stretch has no ±hops sibling in the map).
      int cur = idx;
      bool ok = true;
      for (int hop = 0; hop < hops; ++hop) {
        const auto& lane = map.lanes[cur];
        const std::string& neighbor_id =
          right_side ? lane.right_neighbor_id : lane.left_neighbor_id;
        if (neighbor_id.empty()) {
          ok = false;
          break;
        }
        const auto it = index_by_id.find(neighbor_id);
        if (it == index_by_id.end()) {
          ok = false;
          break;
        }
        cur = it->second;
      }
      if (!ok) {
        continue;
      }
      append_dedup(out, map.lanes[cur].centerline);
    }
    return out;
  }

  void truncate_polyline_at(
    offline_map::Polyline2D& polyline, float x, float y) {
    auto& pts = polyline.points;
    if (pts.size() < 2) {
      return;
    }
    int best = 0;
    float best_d2 = std::numeric_limits<float>::infinity();
    for (int i = 0; i < (int)pts.size(); ++i) {
      const float dx = pts[i].x - x;
      const float dy = pts[i].y - y;
      const float d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best = i;
      }
    }
    // Keep [0..best]. Discretization error vs the true projection point
    // is bounded by the polyline sampling step (~2 m), small enough that
    // the planners' goal tolerance absorbs it.
    pts.resize(best + 1);
  }

  std::vector<int> auto_forward_route(
    const OfflineMap& map, int start_lane_index, double min_distance_m) {
    std::vector<int> path;
    if (start_lane_index < 0 || start_lane_index >= (int)map.lanes.size()) {
      return path;
    }
    const auto index_by_id = build_lane_index(map);
    path.push_back(start_lane_index);
    double covered = lane_length(map.lanes[start_lane_index]);
    int cur = start_lane_index;

    // Guard against pathological cycles in successor data.
    const std::size_t max_steps = map.lanes.size();
    std::size_t steps = 0;
    while (covered < min_distance_m && steps < max_steps) {
      const int next = pick_straight_successor(map, cur, index_by_id);
      if (next < 0) {
        break;
      }
      if (std::find(path.begin(), path.end(), next) != path.end()) {
        break;  // loop detected
      }
      path.push_back(next);
      covered += lane_length(map.lanes[next]);
      cur = next;
      ++steps;
    }
    return path;
  }

  std::vector<int> continue_route_past(
    const OfflineMap& map, int goal_lane_index, double extend_distance_m) {
    std::vector<int> ext;
    if (goal_lane_index < 0 || goal_lane_index >= (int)map.lanes.size()) {
      return ext;
    }
    const auto index_by_id = build_lane_index(map);
    int cur = goal_lane_index;
    double covered = 0.0;
    const std::size_t max_steps = map.lanes.size();
    std::size_t steps = 0;
    while (covered < extend_distance_m && steps < max_steps) {
      const int next = pick_straight_successor(map, cur, index_by_id);
      if (next < 0) {
        break;  // dead-end: no continuation past the goal
      }
      if (next == goal_lane_index ||
          std::find(ext.begin(), ext.end(), next) != ext.end()) {
        break;  // loop detected
      }
      ext.push_back(next);
      covered += lane_length(map.lanes[next]);
      cur = next;
      ++steps;
    }
    return ext;
  }

  float min_dist_to_chain(
    const OfflineMap& map, const std::vector<int>& chain, float x, float y) {
    const Point2D p {x, y};
    float best = std::numeric_limits<float>::infinity();
    for (int li : chain) {
      if (li < 0 || li >= (int)map.lanes.size()) {
        continue;
      }
      best = std::min(best, lane_dist2_to_point(map.lanes[li], p));
    }
    return std::sqrt(best);
  }

  int nearest_chain_lane(
    const OfflineMap& map, const std::vector<int>& chain, float x, float y) {
    const Point2D p {x, y};
    int best = -1;
    float best_d2 = std::numeric_limits<float>::infinity();
    for (int i = 0; i < (int)chain.size(); ++i) {
      const int li = chain[i];
      if (li < 0 || li >= (int)map.lanes.size()) {
        continue;
      }
      const float d2 = lane_dist2_to_point(map.lanes[li], p);
      if (d2 < best_d2) {
        best_d2 = d2;
        best = i;
      }
    }
    return best;
  }

}  // namespace snu_taxi::route_planner
