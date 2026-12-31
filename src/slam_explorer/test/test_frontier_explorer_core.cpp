#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "slam_explorer/core/frontier_explorer_core.hpp"

namespace {

using namespace slam_explorer::core;

void check(bool cond, const std::string& msg) {
  if (!cond) {
    throw std::runtime_error("TEST FAILED: " + msg);
  }
}

OccupancyGrid2D makeGrid(int w, int h, double res, double ox, double oy, int8_t fill) {
  OccupancyGrid2D g;
  g.width      = w;
  g.height     = h;
  g.resolution = res;
  g.origin_x   = ox;
  g.origin_y   = oy;
  g.data.assign(static_cast<size_t>(w) * static_cast<size_t>(h), fill);
  return g;
}

void fillRect(OccupancyGrid2D& g, int x0, int y0, int x1, int y1, int8_t val) {
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      if (g.inBounds(x, y)) {
        g.data[static_cast<size_t>(y) * static_cast<size_t>(g.width) + static_cast<size_t>(x)] = val;
      }
    }
  }
}

void test_frontier_detection_and_reachability() {
  // 50x50 grid at 0.2m resolution (10m x 10m), all unknown initially
  auto map = makeGrid(50, 50, 0.2, 0.0, 0.0, -1);

  // Free corridor connected to robot at (1.0, 5.0) -> cell (5, 25)
  fillRect(map, 2, 20, 20, 30, 0);
  // Solid wall blocking off an isolated free pocket on the right side
  fillRect(map, 26, 10, 28, 40, 100);
  fillRect(map, 32, 20, 44, 30, 0);  // Isolated room (unreachable)

  ExplorerConfig cfg;
  cfg.obstacle_clearance_m    = 0.25;
  cfg.min_frontier_cells      = 4;
  cfg.min_frontier_length_m   = 0.4;
  cfg.min_goal_distance_m     = 0.8;
  cfg.info_gain_radius_m      = 2.0;
  cfg.min_unknown_area_m2     = 1.5;
  cfg.require_reachability_bfs = true;

  FrontierExplorerCore core(cfg);
  core.setMap(map);

  const Pose3D robot{1.0, 5.0, 0.0, 0.0};
  auto frontiers = core.detectFrontiers(robot);
  check(!frontiers.empty(), "Should detect frontiers in connected free region");

  for (const auto& f : frontiers) {
    check(f.goal.x < 5.0, "Unreachable pocket behind wall must be filtered out by BFS");
    check(f.unknown_area_m2 >= cfg.min_unknown_area_m2, "Frontier must satisfy min unknown area");
  }
}

void test_scan_gap_rejection_and_anti_ping_pong() {
  // 80x80 grid at 0.2m (16m x 16m), mostly free
  auto map = makeGrid(80, 80, 0.2, 0.0, 0.0, 0);
  // Tiny interior LiDAR scan-gap hole near robot (0.6m x 0.6m = 0.36 m^2)
  fillRect(map, 14, 38, 16, 40, -1);
  // Large true unexplored region to the far right (x >= 10m -> cell x >= 50)
  fillRect(map, 50, 0, 79, 79, -1);
  // Enclose top/bottom/left borders with walls
  fillRect(map, 0, 0, 79, 1, 100);
  fillRect(map, 0, 78, 79, 79, 100);
  fillRect(map, 0, 0, 1, 79, 100);

  ExplorerConfig cfg;
  cfg.obstacle_clearance_m       = 0.3;
  cfg.min_frontier_cells         = 4;
  cfg.min_frontier_length_m      = 0.4;
  cfg.min_goal_distance_m        = 1.0;
  cfg.info_gain_radius_m         = 2.5;
  cfg.min_unknown_area_m2        = 3.0;  // Rejects 0.36m^2 scan-gap hole
  cfg.visited_exclusion_radius_m = 2.0;

  FrontierExplorerCore core(cfg);
  core.setMap(map);

  const Pose3D robot{2.0, 8.0, 0.0, 0.0};
  auto frontiers = core.detectFrontiers(robot);
  check(!frontiers.empty(), "Should detect large unexplored boundary on the right");
  check(frontiers.front().goal.x > 8.0, "Must ignore tiny scan-gap hole and pick large unexplored area");

  // Simulate visiting near (9.5, 8.0) -> visited memory should prevent ping-pong back to (9.5, 8.0)
  core.step(Pose3D{9.5, 8.0, 0.0, 0.0}, 1.0);
  auto after_visit = core.detectFrontiers(Pose3D{6.0, 8.0, 0.0, 0.0});
  for (const auto& f : after_visit) {
    check(std::hypot(f.goal.x - 9.5, f.goal.y - 8.0) >= cfg.visited_exclusion_radius_m - 1e-6,
          "Candidates inside visited exclusion radius must be filtered out");
  }
}

void test_terrain_cost_and_elevation_fusion() {
  auto map = makeGrid(50, 50, 0.2, 0.0, 0.0, -1);
  // Free space from x=[0.6..4.0], y=[1.0..9.0]
  fillRect(map, 3, 5, 20, 45, 0);
  fillRect(map, 2, 4, 21, 4, 100);
  fillRect(map, 2, 46, 21, 46, 100);
  fillRect(map, 2, 4, 2, 46, 100);

  // Terrain cost map marks upper half (y >= 5.0m -> cell y >= 25) as steep slope (cost=95)
  auto terrain = makeGrid(50, 50, 0.2, 0.0, 0.0, 5);
  fillRect(terrain, 0, 25, 49, 49, 95);

  std::vector<Eigen::Vector3f> cloud;
  for (float x = 0.0f; x <= 6.0f; x += 0.25f) {
    for (float y = 0.0f; y <= 6.0f; y += 0.25f) {
      cloud.emplace_back(x, y, 0.2f * x);
    }
  }

  ExplorerConfig cfg;
  cfg.use_terrain_cost_map  = true;
  cfg.max_terrain_cost      = 80;
  cfg.obstacle_clearance_m  = 0.25;
  cfg.min_frontier_cells    = 4;
  cfg.min_frontier_length_m = 0.4;
  cfg.min_goal_distance_m   = 0.8;
  cfg.info_gain_radius_m    = 2.0;
  cfg.min_unknown_area_m2   = 1.5;

  FrontierExplorerCore core(cfg);
  core.setMap(map);
  core.setTerrainCostMap(terrain);
  core.setElevationPoints(cloud);

  const Pose3D robot{1.2, 2.5, 0.24, 0.0};
  auto frontiers = core.detectFrontiers(robot);
  check(!frontiers.empty(), "Should detect traversable lower-half frontier");
  for (const auto& f : frontiers) {
    check(f.goal.y < 5.0, "High-cost steep terrain frontier should be excluded");
    check(f.goal.z > 0.40 && f.goal.z < 1.0, "Goal Z should reflect 2.5D terrain elevation");
  }
}

void test_stuck_blacklist_and_return_to_home() {
  auto map = makeGrid(40, 40, 0.2, 0.0, 0.0, -1);
  fillRect(map, 4, 4, 24, 34, 0);
  fillRect(map, 3, 3, 25, 3, 100);
  fillRect(map, 3, 35, 25, 35, 100);
  fillRect(map, 3, 3, 3, 35, 100);
  fillRect(map, 25, 3, 25, 14, 100);
  fillRect(map, 25, 24, 25, 35, 100);

  ExplorerConfig cfg;
  cfg.auto_start                 = true;
  cfg.return_to_home             = true;
  cfg.auto_save_map              = true;
  cfg.obstacle_clearance_m       = 0.25;
  cfg.min_frontier_cells         = 4;
  cfg.min_frontier_length_m      = 0.4;
  cfg.min_goal_distance_m        = 0.8;
  cfg.info_gain_radius_m         = 2.0;
  cfg.min_unknown_area_m2        = 1.5;
  cfg.visited_exclusion_radius_m = 1.0;
  cfg.progress_timeout_sec       = 5.0;
  cfg.no_frontier_confirm_count  = 2;
  cfg.home_reached_radius_m      = 0.5;
  cfg.blacklist_radius_m         = 2.0;

  FrontierExplorerCore core(cfg);
  core.setMap(map);

  const Pose3D start_pose{1.5, 3.8, 0.0, 0.0};
  auto r1 = core.step(start_pose, 0.0);
  check(r1.state == ExplorerState::EXPLORING && r1.publish_goal, "Should publish first frontier goal");

  const Pose3D mid_pose{3.0, 3.8, 0.0, 0.0};
  core.step(mid_pose, 2.0);
  core.step(mid_pose, 8.5);
  check(!core.blacklist().empty(), "Stalled goal should be added to blacklist");

  auto r_ret = core.step(mid_pose, 9.5);
  if (r_ret.state != ExplorerState::RETURNING_HOME) {
    r_ret = core.step(mid_pose, 10.5);
  }
  check(r_ret.state == ExplorerState::RETURNING_HOME, "Should transition to RETURNING_HOME once no frontiers remain");
  check(r_ret.publish_goal && r_ret.goal.dist2d(start_pose) < 0.05, "Should command return to start_pose");

  auto r_done = core.step(start_pose, 15.0);
  check(r_done.state == ExplorerState::COMPLETED, "Should complete after returning home");
  check(r_done.cancel_nav && r_done.trigger_save_map, "Should cancel nav and trigger optional save_map");
}

}  // namespace

int main() {
  test_frontier_detection_and_reachability();
  test_scan_gap_rejection_and_anti_ping_pong();
  test_terrain_cost_and_elevation_fusion();
  test_stuck_blacklist_and_return_to_home();
  std::cout << "All slam_explorer core tests passed!" << std::endl;
  return 0;
}
