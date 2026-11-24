// route_planner node.
//
// Loads an OfflineMap once at startup, listens to ego odometry and
// goal_request, plans a lane chain (Dijkstra, or a forward fallback without a
// goal) and publishes the nav_msgs/Path route channels the local planners
// consume, plus the map-wide lane markers.

#include "snu_taxi_route_planner/node.hpp"

#include "snu_taxi_offline_map/loader.hpp"
#include "snu_taxi_route_planner/routing.hpp"

#include <snu_taxi_interfaces/msg/goal_request.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <array>
#include <cmath>

#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace snu_taxi::route_planner {

  namespace {

    using snu_taxi_interfaces::msg::GoalRequest;
    using nav_msgs::msg::Odometry;
    using nav_msgs::msg::Path;
    using visualization_msgs::msg::Marker;
    using visualization_msgs::msg::MarkerArray;

    class RoutePlannerNode: public rclcpp::Node {
    public:
      RoutePlannerNode(): rclcpp::Node("route_planner") {
        declare_parameter<std::string>("map_dir", "");
        declare_parameter<std::string>("ego_role_name", "ego_vehicle");
        declare_parameter<std::string>(
          "ego_odometry_topic", "");  // default below depends on ego_role
        declare_parameter<std::string>(
          "goal_request_topic", "");  // default below depends on ego_role
        declare_parameter<double>("auto_goal_distance_m", 80.0);
        declare_parameter<double>("reroute_trigger_distance_m", 2.0);
        // Extend the goal route this far PAST the goal so the local planner
        // always has reference ahead of it (the sampling planner looks
        // max(8 s * v_nom, 40 m) ahead). The goal stop is the planner's job.
        declare_parameter<double>("goal_extend_distance_m", 75.0);
        // Optional initial goal (map frame). When BOTH x and y are finite the
        // node commits a goal route on the first odometry fix — same effect as
        // an RViz 2D Goal Pose click at startup. yaw_deg is optional: when NaN
        // the goal lane is picked by plain nearest distance (no direction
        // preference). A later RViz goal replaces it as usual.
        declare_parameter<double>(
          "initial_goal_x", std::numeric_limits<double>::quiet_NaN());
        declare_parameter<double>(
          "initial_goal_y", std::numeric_limits<double>::quiet_NaN());
        declare_parameter<double>(
          "initial_goal_yaw_deg", std::numeric_limits<double>::quiet_NaN());

        const auto map_dir = get_parameter("map_dir").as_string();
        if (map_dir.empty()) {
          throw std::runtime_error(
            "'map_dir' parameter is required — point it at a map folder "
            "under snu_taxi_offline_map/assets");
        }

        const auto ego = get_parameter("ego_role_name").as_string();
        auto_goal_distance_m_ =
          get_parameter("auto_goal_distance_m").as_double();
        reroute_trigger_distance_m_ =
          get_parameter("reroute_trigger_distance_m").as_double();
        goal_extend_distance_m_ =
          get_parameter("goal_extend_distance_m").as_double();

        try {
          map_ = ::snu_taxi::offline_map::load_offline_map(map_dir);
        } catch (const std::exception& e) {
          RCLCPP_FATAL(
            get_logger(), "Failed to load offline map from %s: %s",
            map_dir.c_str(), e.what());
          throw;
        }
        if (map_.lanes.empty()) {
          throw std::runtime_error(
            "offline map " + map_dir + " has no lanes (" +
            ::snu_taxi::offline_map::kLanesFile + ")");
        }
        RCLCPP_INFO(
          get_logger(),
          "Loaded offline map '%s' (%zu lanes, %zu named_goals) from %s",
          map_.map_id.c_str(), map_.lanes.size(), map_.named_goals.size(),
          map_dir.c_str());

        // Output route topics (the local planners read route/center). transient_local so a late subscriber still
        // gets the latest route.
        const auto latched =
          rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
        const std::string route_ns = "/perception/" + ego + "/route/";
        route_center_pub_ =
          create_publisher<Path>(route_ns + "center", latched);
        // Sibling lanes per hop: hop 1 = "left"/"right" (legacy names), hop
        // N≥2 = "left<N>"/"right<N>". Each polyline only covers stretches
        // where the ±N lane REALLY exists in the map — the planner uses them
        // to decide which lateral candidates are real pavement, up to the
        // whole road width.
        for (int hop = 1; hop <= kMaxSiblingHops; ++hop) {
          const std::string suffix = (hop == 1) ? "" : std::to_string(hop);
          left_sib_pubs_[hop - 1] =
            create_publisher<Path>(route_ns + "left" + suffix, latched);
          right_sib_pubs_[hop - 1] =
            create_publisher<Path>(route_ns + "right" + suffix, latched);
        }

        // Map-wide lane visualization (gray LINE_STRIPs). Published once with
        // transient_local so RViz gets it on attach.
        map_lanes_pub_ = create_publisher<MarkerArray>(
          "/route_planner/" + ego + "/map_lanes", latched);
        publish_map_lanes();

        // Ego odometry — default is the localization boundary every node reads.
        auto odom_topic = get_parameter("ego_odometry_topic").as_string();
        if (odom_topic.empty()) {
          odom_topic = "/localization/" + ego + "/odometry";
        }
        odom_sub_ = create_subscription<Odometry>(
          odom_topic, rclcpp::SensorDataQoS(),
          [this](Odometry::SharedPtr msg) { on_odometry(*msg); });

        auto goal_topic = get_parameter("goal_request_topic").as_string();
        if (goal_topic.empty()) {
          goal_topic = "/route_planner/" + ego + "/goal_request";
        }
        goal_sub_ = create_subscription<GoalRequest>(
          goal_topic, 10,
          [this](GoalRequest::SharedPtr msg) { on_goal_request(*msg); });

        // Seed the pending goal from the initial_goal_* parameters (if given).
        // The first odometry fix triggers recompute_route(), which resolves and
        // COMMITS this goal exactly like an RViz click would.
        {
          const double igx = get_parameter("initial_goal_x").as_double();
          const double igy = get_parameter("initial_goal_y").as_double();
          const double igyaw =
            get_parameter("initial_goal_yaw_deg").as_double();
          if (std::isfinite(igx) && std::isfinite(igy)) {
            GoalRequest g;
            g.pose.header.frame_id = "map";
            g.pose.pose.position.x = igx;
            g.pose.pose.position.y = igy;
            if (std::isfinite(igyaw)) {
              const double half = igyaw * M_PI / 180.0 * 0.5;
              g.pose.pose.orientation.z = std::sin(half);
              g.pose.pose.orientation.w = std::cos(half);
            } else {
              // All-zero quaternion = "no direction" sentinel; resolve_goal
              // falls back to plain nearest-lane selection. Must be set
              // explicitly: a default-constructed Quaternion is (0,0,0,1) =
              // yaw 0, which made a yaw-less goal prefer whatever lane
              // happened to point east (e.g. the opposite lane of a
              // north-bound road → a 1.9 km loop around the campus).
              g.pose.pose.orientation.w = 0.0;
            }
            pending_goal_ = g;
            pending_new_goal_ = true;
            RCLCPP_INFO(
              get_logger(),
              "Initial goal from parameters: (%.2f, %.2f)%s — will commit on "
              "first odometry fix",
              igx, igy, std::isfinite(igyaw) ? " (with yaw)" : "");
          }
        }

        RCLCPP_INFO(
          get_logger(),
          "Subscribed: odom=%s, goal=%s | Publishing route on %s{center,left,"
          "right}",
          odom_topic.c_str(), goal_topic.c_str(), route_ns.c_str());
      }

    private:
      void on_odometry(const Odometry& msg) {
        ego_x_ = (float)msg.pose.pose.position.x;
        ego_y_ = (float)msg.pose.pose.position.y;
        // Track heading too so start_lane picking can prefer the lane
        // going in ego's direction (avoids matching an opposing sibling
        // on bidirectional roads, which sent routes the long way around).
        const auto& q = msg.pose.pose.orientation;
        ego_yaw_ = (float)std::atan2(
          2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        if (!odom_received_) {
          odom_received_ = true;
          RCLCPP_INFO(
            get_logger(), "First ego odometry: (%.2f, %.2f)", ego_x_, ego_y_);
          recompute_route();
          return;
        }
        // Reroute if ego has moved enough since the last compute (default 2 m).
        const float dx = ego_x_ - last_compute_x_;
        const float dy = ego_y_ - last_compute_y_;
        if (std::sqrt(dx * dx + dy * dy) > (float)reroute_trigger_distance_m_) {
          recompute_route();
        }
      }

      void on_goal_request(const GoalRequest& msg) {
        pending_goal_ = msg;
        // Only a GENUINELY different goal re-searches (and thus may change the
        // committed direction). An identical / re-published goal is ignored so
        // it can't flip the committed route.
        const auto g = resolve_goal();
        bool differs = true;
        if (g && committed_goal_) {
          const float ddx = g->second.first - committed_goal_->second.first;
          const float ddy = g->second.second - committed_goal_->second.second;
          if (std::sqrt(ddx * ddx + ddy * ddy) < 0.5f) {
            differs = false;
          }
        } else if (!g && !committed_goal_) {
          differs = false;
        }
        if (!msg.named_goal_id.empty()) {
          RCLCPP_INFO(
            get_logger(), "Goal request: named='%s'%s",
            msg.named_goal_id.c_str(), differs ? "" : " (unchanged, ignored)");
        } else {
          RCLCPP_INFO(
            get_logger(), "Goal request: pose (%.2f, %.2f)%s",
            msg.pose.pose.position.x, msg.pose.pose.position.y,
            differs ? "" : " (unchanged, ignored)");
        }
        if (differs) {
          pending_new_goal_ = true;
          recompute_route();
        }
      }

      // Resolve the current goal request to a (lane_index, point) target.
      // Returns nullopt when no goal is pending.
      std::optional<std::pair<int, std::pair<float, float>>> resolve_goal()
        const {
        if (!pending_goal_) {
          return std::nullopt;
        }
        if (!pending_goal_->named_goal_id.empty()) {
          const int gi =
            find_named_goal_index(map_, pending_goal_->named_goal_id);
          if (gi < 0) {
            return std::nullopt;
          }
          const auto& goal = map_.named_goals[gi];
          const auto index_by_id = build_lane_index_local();
          const auto it = index_by_id.find(goal.entry_lane_id);
          if (it == index_by_id.end()) {
            return std::nullopt;
          }
          return std::make_pair(
            it->second, std::make_pair(goal.position.x, goal.position.y));
        }
        const float gx = (float)pending_goal_->pose.pose.position.x;
        const float gy = (float)pending_goal_->pose.pose.position.y;
        // Drag direction (yaw about Z) from the quaternion. rviz 2D Goal
        // Pose sets this from the drag, so we prefer same-direction
        // lanes — keeps a L→R drag from landing on the opposite
        // sibling. An ALL-ZERO quaternion (not a valid rotation) is the
        // "no direction given" sentinel used by initial_goal_* parameters
        // → pick the plain nearest lane instead.
        const auto& q = pending_goal_->pose.pose.orientation;
        int li = -1;
        if (q.w == 0.0 && q.x == 0.0 && q.y == 0.0 && q.z == 0.0) {
          li = nearest_lane_index(map_, gx, gy);
        } else {
          const float yaw = (float)std::atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          li = nearest_lane_index_with_yaw(map_, gx, gy, yaw);
        }
        if (li < 0) {
          return std::nullopt;
        }
        return std::make_pair(li, std::make_pair(gx, gy));
      }

      // Lane-id -> index lookup. Tiny helper to keep resolve_goal readable;
      // built on demand since the offline map is loaded once.
      std::unordered_map<std::string, int> build_lane_index_local() const {
        std::unordered_map<std::string, int> idx;
        idx.reserve(map_.lanes.size());
        for (int i = 0; i < (int)map_.lanes.size(); ++i) {
          idx.emplace(map_.lanes[i].id, i);
        }
        return idx;
      }

      // Find current lane, resolve goal (if any), run graph search or the
      // forward fallback, log the resulting lane chain and publish it.
      void recompute_route() {
        if (!odom_received_) {
          return;
        }

        // Re-DECIDE the global road/lane/turn sequence ONLY when: no committed
        // route yet, a genuinely new goal arrived (pending_new_goal_), or the
        // ego has truly left the committed chain. Otherwise KEEP the committed
        // direction and just extend the tail + prune passed lanes — so the
        // route never flip-flops (e.g. right-turn → straight) under the ego.
        // Lane changes within the fixed route are the local planner's job.
        const bool need_search = committed_route_.empty() ||
          pending_new_goal_ ||
          min_dist_to_chain(map_, committed_route_, ego_x_, ego_y_) >
            (float)off_route_threshold_m_;

        if (need_search) {
          const int start_lane = sticky_start_lane(
            map_, ego_x_, ego_y_, ego_yaw_, committed_route_, 2.5f);
          if (start_lane < 0) {
            RCLCPP_WARN(get_logger(), "No lane near ego — empty map?");
            return;
          }
          std::vector<int> route;
          std::string mode;
          const auto goal = resolve_goal();
          if (goal) {
            route = find_route(map_, start_lane, goal->first);
            if (route.empty()) {
              RCLCPP_WARN(
                get_logger(),
                "No graph path from lane '%s' to lane '%s' — forward fallback",
                map_.lanes[start_lane].id.c_str(),
                map_.lanes[goal->first].id.c_str());
              route =
                auto_forward_route(map_, start_lane, auto_goal_distance_m_);
              mode = "fallback";
            } else {
              // Extend PAST the goal so the planner always has reference
              // beyond it.
              const auto ext =
                continue_route_past(map_, goal->first, goal_extend_distance_m_);
              route.insert(route.end(), ext.begin(), ext.end());
              mode = "goal";
            }
            committed_goal_ = goal;
          } else {
            route = auto_forward_route(map_, start_lane, auto_goal_distance_m_);
            mode = "forward";
            committed_goal_ = std::nullopt;
          }
          if (route.empty()) {
            return;
          }
          drop_finished_start_lane(map_, route, ego_x_, ego_y_);
          committed_route_ = route;
          last_route_ = route;
          pending_new_goal_ = false;
          log_route_summary(mode, committed_route_);
        } else {
          // Hold the committed direction; only grow the tail forward and drop
          // passed lanes. No re-search → the turn under the ego is frozen.
          maybe_extend_tail();
          prune_behind_ego();
        }

        if (!committed_route_.empty()) {
          publish_route(committed_route_, std::nullopt);
          last_compute_x_ = ego_x_;
          last_compute_y_ = ego_y_;
        }
      }

      // Grow the committed chain forward (never re-deciding a junction under
      // the ego) so the remaining distance ahead always exceeds the local
      // planner's look-ahead — the reference never runs out near the goal.
      void maybe_extend_tail() {
        if (committed_route_.empty()) {
          return;
        }
        const int cur =
          nearest_chain_lane(map_, committed_route_, ego_x_, ego_y_);
        if (cur < 0) {
          return;
        }
        // Exclude the partially-traversed CURRENT lane (start at cur+1) so
        // 'ahead' is a lower bound on true distance ahead, never an overcount.
        // (Summing from cur counted the whole current lane — mean ~49m — even
        // when the ego was at its far end, so extension fired ~one lane too
        // late and the reference ran out under the planner's look-ahead.)
        double ahead = 0.0;
        for (int i = cur + 1; i < (int)committed_route_.size(); ++i) {
          ahead += lane_length(map_.lanes[committed_route_[i]]);
        }
        if (ahead >= route_ahead_min_m_) {
          return;
        }
        const auto ext =
          continue_route_past(map_, committed_route_.back(), extend_chunk_m_);
        for (int li : ext) {
          if (
            std::find(committed_route_.begin(), committed_route_.end(), li) ==
            committed_route_.end()) {
            committed_route_.push_back(li);
          }
        }
      }

      // Drop lanes the ego has passed (keep 1 behind) so the committed chain
      // stays bounded.
      void prune_behind_ego() {
        if (committed_route_.size() <= 2) {
          return;
        }
        const int cur =
          nearest_chain_lane(map_, committed_route_, ego_x_, ego_y_);
        const int keep_back = 1;
        if (cur - keep_back > 0) {
          committed_route_.erase(
            committed_route_.begin(),
            committed_route_.begin() + (cur - keep_back));
          last_route_ = committed_route_;
        }
      }

      // Stitch route centerline + left/right siblings and publish as
      // nav_msgs/Path (frame "map").
      //
      // Cropping is intentionally not done here — the local planners take
      // the *full* centerline (the sampling planner stops at its end when no
      // goal is set). Cropping would make that end track a sliding window
      // instead of the user-set destination.
      //
      // When `goal_position` is set (goal-driven mode), the center
      // polyline is truncated so its last point lands at the click,
      // not at the goal lane's far end. Siblings are left untrimmed —
      // they're lane-change references (no current planner reads them).
      void publish_route(
        const std::vector<int>& route,
        const std::optional<std::pair<float, float>>& goal_position) {
        const auto stamp = now();
        // Stitch from the geometry view (lateral runs collapsed to their
        // target lane); `route` itself keeps every lane for stickiness/prune.
        const auto geom = collapse_lateral_runs(map_, route);
        auto center = stitch_centerline(map_, geom);
        if (goal_position) {
          truncate_polyline_at(
            center, goal_position->first, goal_position->second);
        }
        route_center_pub_->publish(build_path(center, stamp));
        for (int hop = 1; hop <= kMaxSiblingHops; ++hop) {
          left_sib_pubs_[hop - 1]->publish(build_path(
            stitch_neighbor_centerline(map_, geom, false, hop), stamp));
          right_sib_pubs_[hop - 1]->publish(build_path(
            stitch_neighbor_centerline(map_, geom, true, hop), stamp));
        }
      }

      // Build one LINE_STRIP marker per lane (gray, thin) and publish as a
      // single MarkerArray. Latched + namespaced so a fresh RViz attach
      // shows the full map.
      void publish_map_lanes() {
        MarkerArray array;
        array.markers.reserve(map_.lanes.size());
        const auto stamp = now();
        int marker_id = 0;
        for (const auto& lane : map_.lanes) {
          // Driving lanes only: a view of the traffic lanes, not shoulders / parking lanes.
          if (lane.centerline.points.size() < 2 || !lane.routable()) {
            continue;
          }
          Marker marker;
          marker.header.frame_id = "map";
          marker.header.stamp = stamp;
          marker.ns = "map_lanes";
          marker.id = marker_id++;
          marker.type = Marker::LINE_STRIP;
          marker.action = Marker::ADD;
          marker.pose.orientation.w = 1.0;
          marker.scale.x = 0.08;
          marker.color.r = 0.55f;
          marker.color.g = 0.55f;
          marker.color.b = 0.55f;
          marker.color.a = 0.55f;
          marker.points.reserve(lane.centerline.points.size());
          for (const auto& p : lane.centerline.points) {
            geometry_msgs::msg::Point pt;
            pt.x = p.x;
            pt.y = p.y;
            pt.z = 0.0;
            marker.points.push_back(pt);
          }
          array.markers.push_back(std::move(marker));
        }
        map_lanes_pub_->publish(array);
        RCLCPP_INFO(
          get_logger(), "Published map_lanes MarkerArray (%zu lanes)",
          array.markers.size());
      }

      Path build_path(
        const ::snu_taxi::offline_map::Polyline2D& poly,
        const rclcpp::Time& stamp) const {
        Path msg;
        msg.header.frame_id = "map";
        msg.header.stamp = stamp;
        msg.poses.reserve(poly.points.size());
        for (const auto& p : poly.points) {
          geometry_msgs::msg::PoseStamped ps;
          ps.header = msg.header;
          ps.pose.position.x = p.x;
          ps.pose.position.y = p.y;
          ps.pose.position.z = 0.0;
          ps.pose.orientation.w = 1.0;
          msg.poses.push_back(ps);
        }
        return msg;
      }

      void log_route_summary(
        const std::string& mode, const std::vector<int>& route) const {
        if (route.empty()) {
          RCLCPP_WARN(get_logger(), "Route compute returned empty path");
          return;
        }
        std::ostringstream oss;
        oss << "Route [" << mode << "] " << route.size() << " lanes: ";
        const std::size_t preview_n = std::min<std::size_t>(route.size(), 5);
        for (std::size_t i = 0; i < preview_n; ++i) {
          if (i > 0) {
            oss << " -> ";
          }
          oss << map_.lanes[route[i]].id;
        }
        if (route.size() > preview_n) {
          oss << " -> ... (+" << (route.size() - preview_n) << " more)";
        }
        RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
      }

      ::snu_taxi::offline_map::OfflineMap map_;
      double auto_goal_distance_m_ = 0.0;
      double reroute_trigger_distance_m_ = 0.0;
      double goal_extend_distance_m_ = 75.0;

      bool odom_received_ = false;
      float ego_x_ = 0.0f;
      float ego_y_ = 0.0f;
      float ego_yaw_ = 0.0f;
      // Ego pose at the time of the last successful recompute — used to
      // gate reroute_trigger_distance_m.
      float last_compute_x_ = 0.0f;
      float last_compute_y_ = 0.0f;
      std::optional<GoalRequest> pending_goal_;
      std::vector<int> last_route_;

      // ── Committed route (the FIXED global road/lane/turn sequence) ─────────
      // Once decided it is NOT re-searched every reroute tick (which re-decided
      // the direction, e.g. flipping a right turn to straight); the 3m tick
      // only extends the tail forward and prunes passed lanes. A fresh search
      // runs ONLY on a genuinely new goal (pending_new_goal_) or when the ego
      // truly leaves the committed chain (ego_off_committed_route). Lane
      // changes are handled downstream by the local PathSampler, WITHIN this
      // fixed route.
      std::vector<int> committed_route_;
      std::optional<std::pair<int, std::pair<float, float>>> committed_goal_;
      bool pending_new_goal_ = false;
      double off_route_threshold_m_ =
        6.0;  // > lane half-width + tracking error
      double route_ahead_min_m_ =
        120.0;  // extend tail if remaining-ahead < this (well above the
                // planner look-ahead + one p90 lane)
      double extend_chunk_m_ =
        80.0;  // forward chunk per extension (big enough a single quantized
               // drop can't cross the planner look-ahead)

      // Max sibling-lane hops published each side (covers up to a 9-lane
      // road).
      static constexpr int kMaxSiblingHops = 4;

      rclcpp::Publisher<Path>::SharedPtr route_center_pub_;
      std::array<rclcpp::Publisher<Path>::SharedPtr, kMaxSiblingHops>
        left_sib_pubs_;
      std::array<rclcpp::Publisher<Path>::SharedPtr, kMaxSiblingHops>
        right_sib_pubs_;
      rclcpp::Publisher<MarkerArray>::SharedPtr map_lanes_pub_;
      rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
      rclcpp::Subscription<GoalRequest>::SharedPtr goal_sub_;
    };

  }  // namespace

  std::shared_ptr<rclcpp::Node> make_route_planner_node() {
    return std::make_shared<RoutePlannerNode>();
  }

}  // namespace snu_taxi::route_planner
