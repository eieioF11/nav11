#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace slam_explorer::core {

enum class ExplorerState {
  IDLE,
  INITIALIZING,
  EXPLORING,
  RETURNING_HOME,
  PAUSED,
  COMPLETED
};

inline std::string to_string(ExplorerState state) {
  switch (state) {
    case ExplorerState::IDLE:           return "idle";
    case ExplorerState::INITIALIZING:   return "initializing";
    case ExplorerState::EXPLORING:      return "exploring";
    case ExplorerState::RETURNING_HOME: return "returning_home";
    case ExplorerState::PAUSED:         return "paused";
    case ExplorerState::COMPLETED:      return "completed";
  }
  return "unknown";
}

struct Pose3D {
  double x   = 0.0;
  double y   = 0.0;
  double z   = 0.0;
  double yaw = 0.0;

  double dist2d(const Pose3D& other) const {
    return std::hypot(x - other.x, y - other.y);
  }
};

struct OccupancyGrid2D {
  double resolution = 0.05;
  int width         = 0;
  int height        = 0;
  double origin_x   = 0.0;
  double origin_y   = 0.0;
  std::vector<int8_t> data;  // -1: unknown, 0..100: occupancy / cost

  bool empty() const {
    return width <= 0 || height <= 0 || resolution <= 0.0 ||
           static_cast<int>(data.size()) < width * height;
  }

  bool inBounds(int gx, int gy) const {
    return gx >= 0 && gx < width && gy >= 0 && gy < height;
  }

  int8_t at(int gx, int gy) const {
    return data[static_cast<size_t>(gy) * static_cast<size_t>(width) + static_cast<size_t>(gx)];
  }

  bool worldToGrid(double wx, double wy, int& gx, int& gy) const {
    if (resolution <= 0.0) return false;
    gx = static_cast<int>(std::floor((wx - origin_x) / resolution));
    gy = static_cast<int>(std::floor((wy - origin_y) / resolution));
    return inBounds(gx, gy);
  }

  Eigen::Vector2d gridToWorld(int gx, int gy) const {
    return Eigen::Vector2d(
        origin_x + (static_cast<double>(gx) + 0.5) * resolution,
        origin_y + (static_cast<double>(gy) + 0.5) * resolution);
  }
};

/**
 * @brief Lightweight 2.5D ground-elevation grid built from the 3D global map point cloud.
 */
struct ElevationGrid25D {
  double resolution = 0.5;
  int width         = 0;
  int height        = 0;
  double origin_x   = 0.0;
  double origin_y   = 0.0;
  std::vector<float> min_z;
  std::vector<uint8_t> valid;

  bool empty() const {
    return width <= 0 || height <= 0 || resolution <= 0.0 || valid.empty();
  }

  void buildFromPoints(const std::vector<Eigen::Vector3f>& points, double res = 0.5) {
    resolution = (res > 0.05) ? res : 0.5;
    width      = 0;
    height     = 0;
    min_z.clear();
    valid.clear();
    if (points.empty()) return;

    float min_x = points[0].x(), max_x = points[0].x();
    float min_y = points[0].y(), max_y = points[0].y();
    for (const auto& p : points) {
      if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) continue;
      if (p.x() < min_x) min_x = p.x();
      if (p.x() > max_x) max_x = p.x();
      if (p.y() < min_y) min_y = p.y();
      if (p.y() > max_y) max_y = p.y();
    }

    origin_x = static_cast<double>(min_x) - resolution;
    origin_y = static_cast<double>(min_y) - resolution;
    width    = static_cast<int>(std::ceil((static_cast<double>(max_x) - origin_x) / resolution)) + 2;
    height   = static_cast<int>(std::ceil((static_cast<double>(max_y) - origin_y) / resolution)) + 2;

    constexpr int kMaxDim = 4000;
    if (width <= 0 || height <= 0 || width > kMaxDim || height > kMaxDim) {
      width = height = 0;
      return;
    }

    const size_t total = static_cast<size_t>(width) * static_cast<size_t>(height);
    min_z.assign(total, 1e9f);
    valid.assign(total, 0);

    for (const auto& p : points) {
      if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) continue;
      const int gx = static_cast<int>(std::floor((static_cast<double>(p.x()) - origin_x) / resolution));
      const int gy = static_cast<int>(std::floor((static_cast<double>(p.y()) - origin_y) / resolution));
      if (gx < 0 || gx >= width || gy < 0 || gy >= height) continue;
      const size_t idx = static_cast<size_t>(gy) * static_cast<size_t>(width) + static_cast<size_t>(gx);
      if (!valid[idx] || p.z() < min_z[idx]) {
        min_z[idx] = p.z();
        valid[idx] = 1;
      }
    }
  }

  std::optional<double> queryElevation(double wx, double wy, int search_radius_cells = 2) const {
    if (empty()) return std::nullopt;
    const int cx = static_cast<int>(std::floor((wx - origin_x) / resolution));
    const int cy = static_cast<int>(std::floor((wy - origin_y) / resolution));

    double sum_z = 0.0;
    double sum_w = 0.0;
    for (int dy = -search_radius_cells; dy <= search_radius_cells; ++dy) {
      const int gy = cy + dy;
      if (gy < 0 || gy >= height) continue;
      for (int dx = -search_radius_cells; dx <= search_radius_cells; ++dx) {
        const int gx = cx + dx;
        if (gx < 0 || gx >= width) continue;
        const size_t idx = static_cast<size_t>(gy) * static_cast<size_t>(width) + static_cast<size_t>(gx);
        if (!valid[idx]) continue;
        const double d2 = static_cast<double>(dx * dx + dy * dy);
        const double w  = 1.0 / (1.0 + d2);
        sum_z += w * static_cast<double>(min_z[idx]);
        sum_w += w;
      }
    }
    if (sum_w <= 0.0) return std::nullopt;
    return sum_z / sum_w;
  }
};

struct Frontier {
  int id                  = 0;
  int size                = 0;    // Number of frontier cells in cluster
  double length_m         = 0.0;  // Approximate span in meters
  double unknown_area_m2  = 0.0;  // True unknown area [m^2] within info_gain_radius_m
  Pose3D goal;                    // Safe representative goal pose in map frame
  double distance         = 0.0;  // BFS geodesic distance (or Euclidean fallback) from robot [m]
  double terrain_cost     = 0.0;  // 0..100 terrain cost at goal (0 if unavailable)
  double score            = 0.0;  // Higher is better
  std::vector<Eigen::Vector2d> cells_world;
};

struct BlacklistEntry {
  double x         = 0.0;
  double y         = 0.0;
  double stamp_sec = 0.0;
  int fail_count   = 1;
};

struct ExplorerConfig {
  // Lifecycle / return-to-home / map saving
  bool auto_start                = true;
  bool return_to_home            = true;   // Return to start pose after exploration finishes (promotes loop closure)
  bool auto_save_map             = false;  // Optional: trigger /save_map when exploration (+ return home) completes

  // Map thresholds
  int free_threshold             = 25;     // OccupancyGrid value <= free_threshold is considered free
  int occupied_threshold         = 65;     // OccupancyGrid value >= occupied_threshold is considered occupied
  double obstacle_clearance_m    = 0.60;   // Minimum clearance from /map obstacles around candidate goal [m]

  // 2.5D terrain costmap fusion (/global_path_planning/terrain_cost_map)
  bool use_terrain_cost_map      = true;
  int max_terrain_cost           = 80;     // Cells with terrain cost >= max_terrain_cost are non-traversable
  double elevation_grid_res      = 0.5;    // Resolution for 3D global map elevation lookup [m]
  double max_elevation_jump      = 2.0;    // Clamp estimated goal Z relative to robot Z [m]

  // Frontier clustering & true information-gain filtering
  int min_frontier_cells         = 6;      // Minimum cells per frontier cluster
  double min_frontier_length_m   = 0.70;   // Minimum cluster physical length [m]
  double max_cluster_diameter_m  = 4.5;    // Split very long frontiers into sub-clusters [m]
  double min_goal_distance_m     = 1.80;   // Ignore frontiers closer than this to avoid short ping-pong [m]
  double max_exploration_radius  = 0.0;    // <= 0 disables radius limit (distance from home) [m]
  bool require_reachability_bfs  = true;   // Only keep frontiers connected to robot through free/traversable space
  double goal_standoff_m         = 0.50;   // Pull representative goal into known free space for safety [m]
  double info_gain_radius_m      = 3.0;    // Radius around candidate goal to measure true unknown area [m]
  double min_unknown_area_m2     = 4.0;    // Ignore tiny scan-gap/shadow holes smaller than this unknown area [m^2]

  // Visited-region memory (anti-ping-pong)
  double visited_record_step_m      = 1.0;  // Spatial spacing for recording robot path breadcrumbs [m]
  double visited_exclusion_radius_m = 2.2;  // Exclude candidate goals within this distance of already-visited spots [m]
  double visited_penalty_radius_m   = 5.0;  // Apply soft repulsion penalty within this radius of visited spots [m]

  // Scoring weights (higher score wins)
  double weight_info             = 3.0;    // Information gain weight: sqrt(unknown_area_m2)
  double weight_distance         = 0.35;   // BFS path distance penalty [/m]
  double weight_heading          = 1.6;    // Alignment with robot heading & recent travel momentum [-1..+1]
  double weight_terrain          = 1.5;    // Penalty for terrain cost [0..1]
  double weight_visited          = 3.5;    // Penalty for proximity to already-visited areas [0..1]
  double weight_hysteresis       = 1.5;    // Bonus for staying near active goal to avoid oscillation
  double hysteresis_radius_m     = 2.0;    // Distance threshold to apply hysteresis bonus [m]

  // Progress / stuck / completion / early-replan parameters
  double goal_reached_radius_m       = 1.1;   // Consider frontier goal reached when within this 2D distance [m]
  double home_reached_radius_m       = 0.90;  // Consider home reached when within this 2D distance [m]
  double goal_timeout_sec            = 45.0;  // Max time allowed to reach a single frontier goal [s]
  double home_timeout_sec            = 90.0;  // Max time allowed to return home [s]
  double progress_timeout_sec        = 12.0;  // If robot moves less than min_progress_m within this window -> stuck [s]
  double min_progress_m              = 0.30;  // Minimum movement to reset stuck timer [m]
  double blacklist_radius_m          = 1.8;   // Exclude frontiers within this radius of blacklisted goals [m]
  double blacklist_expiry_sec        = 180.0; // 0 = never expire; otherwise retry after map updates [s]
  int no_frontier_confirm_count      = 3;     // Consecutive empty-frontier ticks before concluding exploration
  bool enable_early_replan           = true;  // Advance early once active goal's surrounding unknown area is cleared
  double early_replan_min_unknown_m2 = 2.5;   // Replan early when unknown area around active goal drops below this [m^2]

  // Initial kick when /map hasn't been populated yet (e.g. LIO waiting for first keyframe motion)
  bool enable_initial_kick       = true;
  double initial_map_wait_sec    = 3.0;    // Wait this long for /map before sending a small forward kick goal [s]
  double initial_kick_distance_m = 0.8;    // Forward kick distance [m]
};

struct StepResult {
  ExplorerState state            = ExplorerState::IDLE;
  bool publish_goal              = false;
  Pose3D goal;
  bool cancel_nav                = false;
  bool trigger_save_map          = false;
  std::string event_message;
  std::vector<Frontier> frontiers;
  std::optional<int> selected_frontier_id;
};

}  // namespace slam_explorer::core
