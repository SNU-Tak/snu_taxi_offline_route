#include "snu_taxi_route_planner/routing.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

using snu_taxi::route_planner::collapse_lateral_runs;
using snu_taxi::route_planner::drop_finished_start_lane;
using snu_taxi::route_planner::stitch_centerline;
using snu_taxi::offline_map::Lane;
using snu_taxi::offline_map::OfflineMap;
using snu_taxi::offline_map::Point2D;

namespace {

  constexpr float kPi = 3.14159265f;
  constexpr float kRadToDeg = 180.0f / kPi;

  // Straight lane along +y at x, sampled every 2 m from y0 to y1.
  Lane straight_lane(const std::string& id, float x, float y0, float y1) {
    Lane lane;
    lane.id = id;
    lane.width = 5.0f;
    for (float y = y0; y <= y1 + 1e-3f; y += 2.0f) {
      lane.centerline.points.push_back({x, y});
    }
    return lane;
  }

  // Connector P ends at the ego's junction node (0, 0) and feeds lane1;
  // lane1..lane3 run side by side to the right (x = 0, 5, 10), heading +y,
  // starting 1 m past the node like exported multi-lane roads.
  OfflineMap junction_map() {
    OfflineMap map;
    Lane p = straight_lane("p", 0.0f, -20.0f, 0.0f);
    p.successor_ids = {"lane1"};
    Lane l1 = straight_lane("lane1", 0.0f, 1.0f, 201.0f);
    Lane l2 = straight_lane("lane2", 5.0f, 1.0f, 201.0f);
    Lane l3 = straight_lane("lane3", 10.0f, 1.0f, 201.0f);
    // +y heading: the left neighbor sits at smaller x
    l1.right_neighbor_id = "lane2";
    l2.left_neighbor_id = "lane1";
    l2.right_neighbor_id = "lane3";
    l3.left_neighbor_id = "lane2";
    map.lanes = {p, l1, l2, l3};
    return map;
  }

  float heading(Point2D a, Point2D b) {
    return std::atan2(b.y - a.y, b.x - a.x);
  }

  float wrap(float a) {
    while (a > kPi)
      a -= 2.0f * kPi;
    while (a < -kPi)
      a += 2.0f * kPi;
    return a;
  }

}  // namespace

TEST(DropFinishedStartLane, DropsConnectorTheEgoHasReachedTheEndOf) {
  const auto map = junction_map();
  std::vector<int> chain = {0, 1, 2, 3};
  drop_finished_start_lane(map, chain, 0.0f, 0.0f);
  EXPECT_EQ(chain, (std::vector<int> {1, 2, 3}));
}

TEST(DropFinishedStartLane, KeepsLaneTheEgoIsStillOn) {
  const auto map = junction_map();
  std::vector<int> chain = {0, 1, 2, 3};
  drop_finished_start_lane(map, chain, 0.0f, -10.0f);
  EXPECT_EQ(chain, (std::vector<int> {0, 1, 2, 3}));
}

TEST(DropFinishedStartLane, KeepsLaneFollowedByALateralHop) {
  // lane1 -> lane2 is a lane change, not a successor: lane1 is still driven.
  const auto map = junction_map();
  std::vector<int> chain = {1, 2, 3};
  drop_finished_start_lane(map, chain, 0.0f, 201.0f);
  EXPECT_EQ(chain, (std::vector<int> {1, 2, 3}));
}

TEST(StitchCenterline, EasesACollapsedRunInsteadOfJumpingSideways) {
  const auto map = junction_map();
  const auto geom = collapse_lateral_runs(map, {0, 1, 2, 3});
  ASSERT_EQ(geom, (std::vector<int> {0, 3}));
  const auto pts = stitch_centerline(map, geom).points;
  ASSERT_GT(pts.size(), 10u);

  std::vector<float> arc = {0.0f};
  float max_step = 0.0f;
  for (std::size_t i = 1; i < pts.size(); ++i) {
    const float d =
      std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    max_step = std::max(max_step, d);
    arc.push_back(arc.back() + d);
  }
  // No sideways segment: a 10 m jump would show up as one long step.
  EXPECT_LT(max_step, 3.0f);

  // Turn test: heading change within a 30 m window stays < 35 deg.
  float worst = 0.0f;
  for (std::size_t i = 1; i < pts.size(); ++i) {
    const float h0 = heading(pts[i - 1], pts[i]);
    for (std::size_t j = i + 1; j < pts.size() && arc[j] - arc[i] < 30.0f;
         ++j) {
      worst = std::max(worst, std::abs(wrap(heading(pts[j - 1], pts[j]) - h0)));
    }
  }
  EXPECT_LT(worst * kRadToDeg, 30.0f);

  // Back on lane3 once the 3.4 m/m transition (34 m for 10 m) is over.
  for (std::size_t i = 0; i < pts.size(); ++i) {
    if (pts[i].y > 1.0f + 34.0f + 1e-3f) {
      EXPECT_NEAR(pts[i].x, 10.0f, 1e-4f);
    }
  }
}

TEST(StitchCenterline, LeavesSuccessorJoinsAlone) {
  const auto map = junction_map();
  const auto pts = stitch_centerline(map, {0, 1}).points;
  const auto& p = map.lanes[0].centerline.points;
  const auto& l1 = map.lanes[1].centerline.points;
  ASSERT_EQ(pts.size(), p.size() + l1.size());
  for (std::size_t i = 0; i < l1.size(); ++i) {
    EXPECT_FLOAT_EQ(pts[p.size() + i].x, l1[i].x);
    EXPECT_FLOAT_EQ(pts[p.size() + i].y, l1[i].y);
  }
}

// Shoulder / parking lanes (lane_type != Driving) are neighbours only: never a
// start / goal lane and never on a route, even when nearer or shorter.
TEST(Routing, NonDrivingLanesAreNotRouted) {
  OfflineMap map = junction_map();
  map.lanes[3].lane_type = "Parking";              // lane3 (x = 10)
  map.lanes[3].successor_ids = {};
  // A point on lane3 snaps to the nearest DRIVING lane (lane2, x = 5).
  const int snapped = snu_taxi::route_planner::nearest_lane_index(map, 10.0f, 50.0f);
  EXPECT_EQ(map.lanes[snapped].id, "lane2");
  const int with_yaw = snu_taxi::route_planner::nearest_lane_index_with_yaw(
    map, 10.0f, 50.0f, kPi / 2);
  EXPECT_EQ(map.lanes[with_yaw].id, "lane2");
  // No route may enter lane3, not even as a lateral hop to reach it.
  const auto route = snu_taxi::route_planner::find_route(map, 1, 3);
  EXPECT_TRUE(route.empty());
}
