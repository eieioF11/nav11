#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <optional>
#include <queue>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "slam_explorer/core/explorer_types.hpp"

namespace slam_explorer::core {

/**
 * @brief Pure C++17 2D/2.5D Hybrid Frontier Exploration Core (ZERO ROS dependencies).
 *
 * Key efficiency mechanisms (anti-ping-pong):
 *  1. True Unknown-Area Information Gain: evaluates real unknown area [m^2] in a
 *     configurable radius around each candidate (counting out-of-bounds map edges as
 *     unexplored space) to reject small 3D-LiDAR scan gaps and tree shadows.
 *  2. Visited-Space Memory: records robot trajectory breadcrumbs and completed goals,
 *     excluding or penalizing candidates inside already-swept areas.
 *  3. Single-pass BFS Geodesic Distance: computes both reachability and true obstacle-
 *     aware path distance from the robot in one BFS pass.
 *  4. Heading & Travel-Momentum Continuity: prefers frontiers aligned with the robot's
 *     current heading and recent travel direction for smooth sweep-like exploration.
 *  5. Goal Commitment & Unknown-Area Early Replanning: stays committed to the active
 *     frontier until arrival or its surrounding unknown area falls below threshold.
 */
class FrontierExplorerCore {
public:
  explicit FrontierExplorerCore(const ExplorerConfig& cfg = ExplorerConfig{}) : cfg_(cfg) {
    state_ = cfg_.auto_start ? ExplorerState::INITIALIZING : ExplorerState::IDLE;
  }

  void setConfig(const ExplorerConfig& cfg) { cfg_ = cfg; }
  const ExplorerConfig& config() const { return cfg_; }

  ExplorerState state() const { return state_; }
  bool hasHome() const { return home_pose_.has_value(); }
  std::optional<Pose3D> homePose() const { return home_pose_; }
  std::optional<Pose3D> activeGoal() const { return active_goal_; }
  const std::vector<BlacklistEntry>& blacklist() const { return blacklist_; }
  const std::vector<Eigen::Vector2d>& visitedPositions() const { return visited_positions_; }

  void setMap(OccupancyGrid2D map) { map_ = std::move(map); }
  void setTerrainCostMap(OccupancyGrid2D terrain_map) { terrain_map_ = std::move(terrain_map); }
  void setElevationPoints(const std::vector<Eigen::Vector3f>& points) {
    elevation_grid_.buildFromPoints(points, cfg_.elevation_grid_res);
  }
  void setNavStatus(const std::string& status) { nav_status_ = status; }

  bool start() {
    if (state_ == ExplorerState::EXPLORING || state_ == ExplorerState::RETURNING_HOME) {
      return true;
    }
    if (state_ == ExplorerState::PAUSED && home_pose_.has_value()) {
      state_              = ExplorerState::EXPLORING;
      active_goal_.reset();
      no_frontier_streak_ = 0;
      return true;
    }
    // Fresh start from IDLE or COMPLETED
    state_              = ExplorerState::INITIALIZING;
    active_goal_.reset();
    blacklist_.clear();
    visited_positions_.clear();
    last_travel_dir_    = Eigen::Vector2d::Zero();
    has_last_pose_      = false;
    no_frontier_streak_ = 0;
    initial_kick_sent_  = false;
    init_start_sec_     = -1.0;
    save_map_triggered_ = false;
    return true;
  }

  void pause() {
    if (state_ == ExplorerState::EXPLORING || state_ == ExplorerState::RETURNING_HOME ||
        state_ == ExplorerState::INITIALIZING) {
      state_ = ExplorerState::PAUSED;
      active_goal_.reset();
    }
  }

  void stop() {
    state_              = ExplorerState::IDLE;
    active_goal_.reset();
    no_frontier_streak_ = 0;
    initial_kick_sent_  = false;
    init_start_sec_     = -1.0;
  }

  bool requestReturnHome(double now_sec) {
    if (!home_pose_.has_value()) return false;
    state_             = ExplorerState::RETURNING_HOME;
    active_goal_       = home_pose_;
    goal_sent_sec_     = now_sec;
    last_progress_sec_ = now_sec;
    home_goal_sent_    = false;
    return true;
  }

  /**
   * @brief Periodic exploration step driven by the ROS node timer (or unit test harness).
   */
  StepResult step(const Pose3D& robot_pose, double now_sec) {
    StepResult res;
    res.state = state_;

    pruneBlacklist(now_sec);

    if (state_ == ExplorerState::IDLE || state_ == ExplorerState::PAUSED ||
        state_ == ExplorerState::COMPLETED) {
      return res;
    }

    // Record starting pose as home on the very first valid pose
    if (!home_pose_.has_value()) {
      home_pose_ = robot_pose;
    }

    // Update visited breadcrumb trail and travel momentum vector
    recordVisitedPose(robot_pose.x, robot_pose.y);
    updateTravelMomentum(robot_pose);

    // -------------------------------------------------------------------------
    // 1. INITIALIZING: Wait for /map to become available (or send initial kick)
    // -------------------------------------------------------------------------
    if (state_ == ExplorerState::INITIALIZING) {
      if (init_start_sec_ < 0.0) {
        init_start_sec_ = now_sec;
      }

      if (!map_.empty()) {
        state_              = ExplorerState::EXPLORING;
        active_goal_.reset();
        no_frontier_streak_ = 0;
        res.state           = state_;
        res.event_message   = "Map received; starting autonomous exploration.";
        // Fall through immediately to EXPLORING on this tick
      } else {
        if (cfg_.enable_initial_kick && !initial_kick_sent_ &&
            (now_sec - init_start_sec_) >= cfg_.initial_map_wait_sec) {
          Pose3D kick;
          kick.x   = robot_pose.x + cfg_.initial_kick_distance_m * std::cos(robot_pose.yaw);
          kick.y   = robot_pose.y + cfg_.initial_kick_distance_m * std::sin(robot_pose.yaw);
          kick.z   = robot_pose.z;
          kick.yaw = robot_pose.yaw;

          initial_kick_sent_ = true;
          res.publish_goal   = true;
          res.goal           = kick;
          res.event_message  = "Waiting for initial /map; sending short initial motion kick to trigger first SLAM keyframe.";
        }
        return res;
      }
    }

    // -------------------------------------------------------------------------
    // 2. RETURNING_HOME: Navigate back to home_pose_ to encourage loop closure
    // -------------------------------------------------------------------------
    if (state_ == ExplorerState::RETURNING_HOME) {
      const Pose3D& home = home_pose_.value();
      if (!home_goal_sent_) {
        Pose3D home_goal = home;
        if (auto ez = estimateElevation(home.x, home.y, robot_pose.z)) {
          home_goal.z = ez.value();
        }
        active_goal_       = home_goal;
        home_goal_sent_    = true;
        goal_sent_sec_     = now_sec;
        last_progress_sec_ = now_sec;
        last_progress_pos_ = robot_pose;
        res.publish_goal   = true;
        res.goal           = home_goal;
        res.event_message  = "Returning to start pose to promote SLAM loop closure.";
        return res;
      }

      const double dist_home = robot_pose.dist2d(home);
      const bool nav_ended   = (nav_status_ == "end");
      if (dist_home <= cfg_.home_reached_radius_m ||
          (nav_ended && dist_home <= cfg_.home_reached_radius_m * 1.8)) {
        return finishExploration("Returned to start pose. Autonomous mapping complete.");
      }

      if (robot_pose.dist2d(last_progress_pos_) >= cfg_.min_progress_m) {
        last_progress_pos_ = robot_pose;
        last_progress_sec_ = now_sec;
      }

      if ((now_sec - goal_sent_sec_) > cfg_.home_timeout_sec ||
          (now_sec - last_progress_sec_) > std::max(cfg_.progress_timeout_sec * 2.0, 20.0)) {
        return finishExploration("Return-to-home timed out or stalled; stopping safely.");
      }
      return res;
    }

    // -------------------------------------------------------------------------
    // 3. EXPLORING: Detect frontiers, monitor active goal, handle completion
    // -------------------------------------------------------------------------
    res.frontiers = detectFrontiers(robot_pose);

    bool need_new_goal = !active_goal_.has_value();

    if (active_goal_.has_value()) {
      const Pose3D& cur_goal = active_goal_.value();
      const double dist_goal = robot_pose.dist2d(cur_goal);

      // Update stuck progress tracker
      if (robot_pose.dist2d(last_progress_pos_) >= cfg_.min_progress_m) {
        last_progress_pos_ = robot_pose;
        last_progress_sec_ = now_sec;
      }

      const bool reached = (dist_goal <= cfg_.goal_reached_radius_m) ||
                           (nav_status_ == "end" && dist_goal <= cfg_.goal_reached_radius_m * 1.8);
      const bool stuck   = (now_sec - last_progress_sec_) > cfg_.progress_timeout_sec;
      const bool timeout = (now_sec - goal_sent_sec_) > cfg_.goal_timeout_sec;

      if (reached) {
        forceRecordVisited(cur_goal.x, cur_goal.y);
        need_new_goal     = true;
        res.event_message = "Reached frontier goal; advancing to next unexplored region.";
        res.frontiers     = detectFrontiers(robot_pose);
      } else if (stuck || timeout) {
        addBlacklist(cur_goal.x, cur_goal.y, now_sec);
        need_new_goal     = true;
        res.event_message = stuck
            ? "Robot stalled toward frontier goal; blacklisted and replanning."
            : "Frontier goal timed out; blacklisted and replanning.";
        res.frontiers     = detectFrontiers(robot_pose);
      } else if (cfg_.enable_early_replan &&
                 computeUnknownAreaNear(cur_goal.x, cur_goal.y, cfg_.info_gain_radius_m) <
                     cfg_.early_replan_min_unknown_m2) {
        forceRecordVisited(cur_goal.x, cur_goal.y);
        need_new_goal     = true;
        res.event_message = "Active frontier region mapped; advancing smoothly to next unexplored region.";
        res.frontiers     = detectFrontiers(robot_pose);
      } else if (nav_status_ == "standby" && (now_sec - goal_sent_sec_) > 3.5) {
        addBlacklist(cur_goal.x, cur_goal.y, now_sec);
        need_new_goal     = true;
        res.event_message = "Navigation became standby before goal arrival; blacklisted and replanning.";
        res.frontiers     = detectFrontiers(robot_pose);
      }
    }

    if (res.frontiers.empty()) {
      ++no_frontier_streak_;
      if (need_new_goal) {
        active_goal_.reset();
      }
      if (!active_goal_.has_value() && no_frontier_streak_ >= std::max(1, cfg_.no_frontier_confirm_count)) {
        if (cfg_.return_to_home && home_pose_.has_value() &&
            robot_pose.dist2d(home_pose_.value()) > cfg_.home_reached_radius_m) {
          state_          = ExplorerState::RETURNING_HOME;
          home_goal_sent_ = false;
          res.state       = state_;
          Pose3D home_goal = home_pose_.value();
          if (auto ez = estimateElevation(home_goal.x, home_goal.y, robot_pose.z)) {
            home_goal.z = ez.value();
          }
          active_goal_       = home_goal;
          home_goal_sent_    = true;
          goal_sent_sec_     = now_sec;
          last_progress_sec_ = now_sec;
          last_progress_pos_ = robot_pose;
          res.publish_goal   = true;
          res.goal           = home_goal;
          res.event_message  = "No significant frontiers remaining; returning to start pose for loop closure.";
          return res;
        }
        return finishExploration("No significant frontiers remaining; autonomous exploration complete.");
      }
      return res;
    }

    no_frontier_streak_ = 0;

    if (need_new_goal) {
      const Frontier& best     = res.frontiers.front();  // Sorted by descending score
      active_goal_             = best.goal;
      goal_sent_sec_           = now_sec;
      last_progress_sec_       = now_sec;
      last_progress_pos_       = robot_pose;
      res.publish_goal         = true;
      res.goal                 = best.goal;
      res.selected_frontier_id = best.id;
      if (res.event_message.empty()) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1)
            << "Selected frontier #" << best.id
            << " (unknown=" << best.unknown_area_m2 << "m^2"
            << ", path_dist=" << best.distance << "m"
            << ", terrain_cost=" << best.terrain_cost << ")";
        res.event_message = oss.str();
      }
    }

    return res;
  }

  /**
   * @brief Detect, cluster, filter, and rank 2D/2.5D frontiers from current map + terrain costmap.
   */
  std::vector<Frontier> detectFrontiers(const Pose3D& robot_pose) const {
    std::vector<Frontier> results;
    if (map_.empty()) return results;

    const int W        = map_.width;
    const int H        = map_.height;
    const size_t total = static_cast<size_t>(W) * static_cast<size_t>(H);

    // 1. Single-pass BFS: computes both reachability mask and obstacle-aware path distance [m]
    std::vector<float> bfs_dist;
    if (cfg_.require_reachability_bfs) {
      bfs_dist = computeBfsDistanceField(robot_pose);
    }

    // 2. Mark valid frontier cells: free, reachable, safe clearance, traversable terrain, adjacent to unknown
    const int clearance_cells = std::max(0, static_cast<int>(std::ceil(cfg_.obstacle_clearance_m / map_.resolution)));
    std::vector<uint8_t> is_frontier(total, 0);

    for (int gy = 1; gy < H - 1; ++gy) {
      for (int gx = 1; gx < W - 1; ++gx) {
        const size_t idx = static_cast<size_t>(gy) * static_cast<size_t>(W) + static_cast<size_t>(gx);
        if (!isFreeCell(map_.data[idx])) continue;
        if (!bfs_dist.empty() && !std::isfinite(bfs_dist[idx])) continue;
        if (!hasUnknownNeighbor8(gx, gy)) continue;

        const Eigen::Vector2d wp = map_.gridToWorld(gx, gy);
        if (!isWithinExplorationBounds(wp.x(), wp.y())) continue;
        if (!isTerrainTraversable(wp.x(), wp.y())) continue;
        if (clearance_cells > 0 && hasObstacleWithin(gx, gy, clearance_cells)) continue;

        is_frontier[idx] = 1;
      }
    }

    // 3. Connected-component clustering (8-connected BFS) with max diameter splitting
    std::vector<uint8_t> visited(total, 0);
    std::vector<std::vector<std::pair<int, int>>> raw_clusters;

    static constexpr int kDx8[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    static constexpr int kDy8[8] = {-1, -1, -1, 0, 0, 1, 1, 1};

    for (int gy = 1; gy < H - 1; ++gy) {
      for (int gx = 1; gx < W - 1; ++gx) {
        const size_t start_idx = static_cast<size_t>(gy) * static_cast<size_t>(W) + static_cast<size_t>(gx);
        if (!is_frontier[start_idx] || visited[start_idx]) continue;

        std::vector<std::pair<int, int>> cluster;
        std::queue<std::pair<int, int>> q;
        q.push({gx, gy});
        visited[start_idx] = 1;

        while (!q.empty()) {
          const auto [cx, cy] = q.front();
          q.pop();
          cluster.emplace_back(cx, cy);

          for (int k = 0; k < 8; ++k) {
            const int nx = cx + kDx8[k];
            const int ny = cy + kDy8[k];
            if (!map_.inBounds(nx, ny)) continue;
            const size_t nidx = static_cast<size_t>(ny) * static_cast<size_t>(W) + static_cast<size_t>(nx);
            if (is_frontier[nidx] && !visited[nidx]) {
              visited[nidx] = 1;
              q.push({nx, ny});
            }
          }
        }

        splitOversizedCluster(cluster, raw_clusters);
      }
    }

    // 4. Build Frontier objects, filter by true unknown area / visited memory / distance / blacklist
    int next_id = 1;
    for (const auto& cluster : raw_clusters) {
      if (static_cast<int>(cluster.size()) < cfg_.min_frontier_cells) continue;

      double sum_x = 0.0, sum_y = 0.0;
      double min_wx = std::numeric_limits<double>::infinity();
      double max_wx = -std::numeric_limits<double>::infinity();
      double min_wy = std::numeric_limits<double>::infinity();
      double max_wy = -std::numeric_limits<double>::infinity();

      std::vector<Eigen::Vector2d> world_pts;
      world_pts.reserve(cluster.size());

      for (const auto& [gx, gy] : cluster) {
        const Eigen::Vector2d wp = map_.gridToWorld(gx, gy);
        world_pts.push_back(wp);
        sum_x += wp.x();
        sum_y += wp.y();
        min_wx = std::min(min_wx, wp.x());
        max_wx = std::max(max_wx, wp.x());
        min_wy = std::min(min_wy, wp.y());
        max_wy = std::max(max_wy, wp.y());
      }

      const double span_m = std::hypot(max_wx - min_wx, max_wy - min_wy) + map_.resolution;
      if (span_m < cfg_.min_frontier_length_m) continue;

      const Eigen::Vector2d centroid(sum_x / static_cast<double>(cluster.size()),
                                     sum_y / static_cast<double>(cluster.size()));

      // Snap representative point to the cluster cell closest to centroid
      Eigen::Vector2d rep = world_pts.front();
      int rep_gx          = cluster.front().first;
      int rep_gy          = cluster.front().second;
      double best_d2      = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < world_pts.size(); ++i) {
        const double d2 = (world_pts[i] - centroid).squaredNorm();
        if (d2 < best_d2) {
          best_d2 = d2;
          rep     = world_pts[i];
          rep_gx  = cluster[i].first;
          rep_gy  = cluster[i].second;
        }
      }

      // Compute direction pointing from known space toward unknown space
      const Eigen::Vector2d unk_dir = computeUnknownDirection(rep_gx, rep_gy);

      // Pull goal slightly into known free space for safe MPC approach
      Eigen::Vector2d goal_xy = rep;
      int goal_gx             = rep_gx;
      int goal_gy             = rep_gy;
      if (cfg_.goal_standoff_m > 0.01 && unk_dir.norm() > 1e-3) {
        const Eigen::Vector2d pulled = rep - unk_dir * cfg_.goal_standoff_m;
        int pgx = 0, pgy = 0;
        if (map_.worldToGrid(pulled.x(), pulled.y(), pgx, pgy) &&
            isFreeCell(map_.at(pgx, pgy)) &&
            isTerrainTraversable(pulled.x(), pulled.y()) &&
            !hasObstacleWithin(pgx, pgy, clearance_cells)) {
          goal_xy = pulled;
          goal_gx = pgx;
          goal_gy = pgy;
        }
      }

      const double euclid_dist = std::hypot(goal_xy.x() - robot_pose.x, goal_xy.y() - robot_pose.y);
      if (euclid_dist < cfg_.min_goal_distance_m) continue;
      if (isBlacklisted(goal_xy.x(), goal_xy.y())) continue;

      // Anti-ping-pong: exclude candidates inside already-visited zone
      const double min_visited_dist = distanceToNearestVisited(goal_xy.x(), goal_xy.y());
      if (cfg_.visited_exclusion_radius_m > 0.0 && min_visited_dist < cfg_.visited_exclusion_radius_m) {
        continue;
      }

      // True unknown-area information gain check (rejects small scan gaps / tree shadows)
      const double unknown_area = computeUnknownAreaNear(rep.x(), rep.y(), cfg_.info_gain_radius_m);
      if (unknown_area < cfg_.min_unknown_area_m2) continue;

      const double t_cost = queryTerrainCost(goal_xy.x(), goal_xy.y());
      if (cfg_.use_terrain_cost_map && t_cost >= static_cast<double>(cfg_.max_terrain_cost)) {
        continue;
      }

      // Use BFS geodesic distance if available, otherwise Euclidean distance
      double path_dist = euclid_dist;
      if (!bfs_dist.empty()) {
        const float d_goal = bfs_dist[static_cast<size_t>(goal_gy) * static_cast<size_t>(W) + static_cast<size_t>(goal_gx)];
        const float d_rep  = bfs_dist[static_cast<size_t>(rep_gy) * static_cast<size_t>(W) + static_cast<size_t>(rep_gx)];
        if (std::isfinite(d_goal)) path_dist = static_cast<double>(d_goal);
        else if (std::isfinite(d_rep)) path_dist = static_cast<double>(d_rep);
      }

      double goal_yaw = std::atan2(goal_xy.y() - robot_pose.y, goal_xy.x() - robot_pose.x);
      if (unk_dir.norm() > 1e-3) {
        goal_yaw = std::atan2(unk_dir.y(), unk_dir.x());
      }

      double goal_z = robot_pose.z;
      if (auto ez = estimateElevation(goal_xy.x(), goal_xy.y(), robot_pose.z)) {
        goal_z = ez.value();
      }

      // Multi-criteria score (higher is better)
      const double info_term = cfg_.weight_info * std::sqrt(unknown_area);
      const double dist_term = cfg_.weight_distance * path_dist;

      const Eigen::Vector2d to_goal_vec(goal_xy.x() - robot_pose.x, goal_xy.y() - robot_pose.y);
      const Eigen::Vector2d to_goal_unit = to_goal_vec / std::max(to_goal_vec.norm(), 1e-6);
      const Eigen::Vector2d head_vec(std::cos(robot_pose.yaw), std::sin(robot_pose.yaw));
      double align = to_goal_unit.dot(head_vec);
      if (last_travel_dir_.norm() > 0.5) {
        align = 0.5 * align + 0.5 * to_goal_unit.dot(last_travel_dir_);
      }
      const double head_term = cfg_.weight_heading * align;

      const double terr_term = cfg_.weight_terrain * (std::clamp(t_cost, 0.0, 100.0) / 100.0);

      double visited_term = 0.0;
      if (cfg_.visited_penalty_radius_m > cfg_.visited_exclusion_radius_m &&
          min_visited_dist < cfg_.visited_penalty_radius_m) {
        const double ratio = 1.0 - (min_visited_dist - cfg_.visited_exclusion_radius_m) /
                                       (cfg_.visited_penalty_radius_m - cfg_.visited_exclusion_radius_m);
        visited_term = cfg_.weight_visited * std::clamp(ratio, 0.0, 1.0);
      }

      double hyst_term = 0.0;
      if (active_goal_.has_value()) {
        const double d_active = std::hypot(goal_xy.x() - active_goal_->x, goal_xy.y() - active_goal_->y);
        if (d_active <= cfg_.hysteresis_radius_m) {
          hyst_term = cfg_.weight_hysteresis * (1.0 - d_active / std::max(cfg_.hysteresis_radius_m, 1e-3));
        }
      }

      Frontier f;
      f.id              = next_id++;
      f.size            = static_cast<int>(cluster.size());
      f.length_m        = span_m;
      f.unknown_area_m2 = unknown_area;
      f.goal            = Pose3D{goal_xy.x(), goal_xy.y(), goal_z, goal_yaw};
      f.distance        = path_dist;
      f.terrain_cost    = t_cost;
      f.score           = info_term - dist_term + head_term - terr_term - visited_term + hyst_term;
      f.cells_world     = std::move(world_pts);
      results.push_back(std::move(f));
    }

    std::sort(results.begin(), results.end(), [](const Frontier& a, const Frontier& b) {
      return a.score > b.score;
    });
    return results;
  }

private:
  ExplorerConfig cfg_;
  ExplorerState state_ = ExplorerState::IDLE;

  OccupancyGrid2D map_;
  OccupancyGrid2D terrain_map_;
  ElevationGrid25D elevation_grid_;
  std::string nav_status_ = "standby";

  std::optional<Pose3D> home_pose_;
  std::optional<Pose3D> active_goal_;
  std::vector<BlacklistEntry> blacklist_;
  std::vector<Eigen::Vector2d> visited_positions_;

  bool has_last_pose_             = false;
  Eigen::Vector2d last_pose_xy_   = Eigen::Vector2d::Zero();
  Eigen::Vector2d last_travel_dir_ = Eigen::Vector2d::Zero();

  double init_start_sec_    = -1.0;
  bool initial_kick_sent_   = false;
  bool home_goal_sent_      = false;
  bool save_map_triggered_  = false;
  double goal_sent_sec_     = 0.0;
  double last_progress_sec_ = 0.0;
  Pose3D last_progress_pos_;
  int no_frontier_streak_   = 0;

  bool isFreeCell(int8_t val) const {
    return val >= 0 && val <= cfg_.free_threshold;
  }

  bool isOccupiedCell(int8_t val) const {
    return val >= cfg_.occupied_threshold;
  }

  void recordVisitedPose(double x, double y) {
    const double step = std::max(0.25, cfg_.visited_record_step_m);
    for (auto it = visited_positions_.rbegin(); it != visited_positions_.rend(); ++it) {
      if (std::hypot(it->x() - x, it->y() - y) < step) {
        return;
      }
    }
    visited_positions_.emplace_back(x, y);
  }

  void forceRecordVisited(double x, double y) {
    for (const auto& p : visited_positions_) {
      if (std::hypot(p.x() - x, p.y() - y) < 0.4) return;
    }
    visited_positions_.emplace_back(x, y);
  }

  double distanceToNearestVisited(double x, double y) const {
    double best = std::numeric_limits<double>::infinity();
    for (const auto& p : visited_positions_) {
      const double d = std::hypot(p.x() - x, p.y() - y);
      if (d < best) best = d;
    }
    return best;
  }

  void updateTravelMomentum(const Pose3D& robot_pose) {
    const Eigen::Vector2d cur(robot_pose.x, robot_pose.y);
    if (!has_last_pose_) {
      last_pose_xy_  = cur;
      has_last_pose_ = true;
      return;
    }
    const Eigen::Vector2d delta = cur - last_pose_xy_;
    const double step_dist      = delta.norm();
    if (step_dist >= 0.4) {
      const Eigen::Vector2d unit = delta / step_dist;
      if (last_travel_dir_.norm() < 0.1) {
        last_travel_dir_ = unit;
      } else {
        // Exponential smoothing for stable sweep direction
        Eigen::Vector2d blended = 0.65 * last_travel_dir_ + 0.35 * unit;
        const double bn         = blended.norm();
        if (bn > 1e-3) last_travel_dir_ = blended / bn;
      }
      last_pose_xy_ = cur;
    }
  }

  bool hasUnknownNeighbor8(int gx, int gy) const {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) continue;
        if (map_.at(gx + dx, gy + dy) < 0) return true;
      }
    }
    return false;
  }

  bool hasObstacleWithin(int gx, int gy, int radius_cells) const {
    const int r2 = radius_cells * radius_cells;
    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      const int ny = gy + dy;
      if (ny < 0 || ny >= map_.height) continue;
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        if (dx * dx + dy * dy > r2) continue;
        const int nx = gx + dx;
        if (nx < 0 || nx >= map_.width) continue;
        if (isOccupiedCell(map_.at(nx, ny))) return true;
      }
    }
    return false;
  }

  bool isWithinExplorationBounds(double wx, double wy) const {
    if (cfg_.max_exploration_radius <= 0.0 || !home_pose_.has_value()) return true;
    const double d = std::hypot(wx - home_pose_->x, wy - home_pose_->y);
    return d <= cfg_.max_exploration_radius;
  }

  double queryTerrainCost(double wx, double wy) const {
    if (!cfg_.use_terrain_cost_map || terrain_map_.empty()) return 0.0;
    int gx = 0, gy = 0;
    if (!terrain_map_.worldToGrid(wx, wy, gx, gy)) return 0.0;
    const int8_t val = terrain_map_.at(gx, gy);
    return (val < 0) ? 0.0 : static_cast<double>(val);
  }

  bool isTerrainTraversable(double wx, double wy) const {
    if (!cfg_.use_terrain_cost_map || terrain_map_.empty()) return true;
    int gx = 0, gy = 0;
    if (!terrain_map_.worldToGrid(wx, wy, gx, gy)) return true;
    const int8_t val = terrain_map_.at(gx, gy);
    if (val < 0) return true;
    return static_cast<int>(val) < cfg_.max_terrain_cost;
  }

  std::optional<double> estimateElevation(double wx, double wy, double fallback_z) const {
    auto ez = elevation_grid_.queryElevation(wx, wy, 2);
    if (!ez.has_value()) return std::nullopt;
    return std::clamp(ez.value(), fallback_z - cfg_.max_elevation_jump,
                      fallback_z + cfg_.max_elevation_jump);
  }

  /**
   * @brief Measure real unexplored area [m^2] within radius_m of (wx, wy).
   *        Cells outside the current OccupancyGrid bounding box are also counted as
   *        unknown (unless outside max_exploration_radius), so outer frontiers are
   *        properly valued above interior LiDAR scan-gap holes.
   */
  double computeUnknownAreaNear(double wx, double wy, double radius_m) const {
    if (map_.empty() || radius_m <= 0.0) return 0.0;
    const int cx = static_cast<int>(std::floor((wx - map_.origin_x) / map_.resolution));
    const int cy = static_cast<int>(std::floor((wy - map_.origin_y) / map_.resolution));
    const int r  = std::max(1, static_cast<int>(std::ceil(radius_m / map_.resolution)));
    const int r2 = r * r;

    // Subsample stride for very fine grids to keep CPU ultra-low
    const int stride       = std::max(1, static_cast<int>(std::round(0.15 / map_.resolution)));
    const double cell_area = (map_.resolution * stride) * (map_.resolution * stride);

    int unknown_samples = 0;
    for (int dy = -r; dy <= r; dy += stride) {
      const int ny = cy + dy;
      for (int dx = -r; dx <= r; dx += stride) {
        if (dx * dx + dy * dy > r2) continue;
        const int nx = cx + dx;
        if (!map_.inBounds(nx, ny)) {
          const Eigen::Vector2d wp = map_.gridToWorld(nx, ny);
          if (isWithinExplorationBounds(wp.x(), wp.y())) {
            ++unknown_samples;
          }
          continue;
        }
        if (map_.at(nx, ny) < 0) {
          ++unknown_samples;
        }
      }
    }
    return static_cast<double>(unknown_samples) * cell_area;
  }

  Eigen::Vector2d computeUnknownDirection(int gx, int gy) const {
    Eigen::Vector2d dir(0.0, 0.0);
    const int r = 3;
    for (int dy = -r; dy <= r; ++dy) {
      const int ny = gy + dy;
      for (int dx = -r; dx <= r; ++dx) {
        if (dx == 0 && dy == 0) continue;
        const int nx = gx + dx;
        if (!map_.inBounds(nx, ny) || map_.at(nx, ny) < 0) {
          dir.x() += static_cast<double>(dx);
          dir.y() += static_cast<double>(dy);
        }
      }
    }
    const double n = dir.norm();
    if (n > 1e-6) return dir / n;
    return Eigen::Vector2d::Zero();
  }

  std::vector<float> computeBfsDistanceField(const Pose3D& robot_pose) const {
    const int W = map_.width;
    const int H = map_.height;
    std::vector<float> dist(static_cast<size_t>(W) * static_cast<size_t>(H),
                            std::numeric_limits<float>::infinity());

    int rx = 0, ry = 0;
    if (!map_.worldToGrid(robot_pose.x, robot_pose.y, rx, ry)) {
      return dist;
    }

    int seed_x = rx, seed_y = ry;
    if (!isFreeCell(map_.at(seed_x, seed_y))) {
      const int search_r = std::max(2, static_cast<int>(std::ceil(1.2 / map_.resolution)));
      bool found         = false;
      int best_d2        = std::numeric_limits<int>::max();
      for (int dy = -search_r; dy <= search_r; ++dy) {
        const int ny = ry + dy;
        if (ny < 0 || ny >= H) continue;
        for (int dx = -search_r; dx <= search_r; ++dx) {
          const int nx = rx + dx;
          if (nx < 0 || nx >= W) continue;
          const int d2 = dx * dx + dy * dy;
          if (d2 < best_d2 && isFreeCell(map_.at(nx, ny))) {
            best_d2 = d2;
            seed_x  = nx;
            seed_y  = ny;
            found   = true;
          }
        }
      }
      if (!found) return dist;
    }

    std::queue<std::pair<int, int>> q;
    q.push({seed_x, seed_y});
    dist[static_cast<size_t>(seed_y) * static_cast<size_t>(W) + static_cast<size_t>(seed_x)] = 0.0f;

    static constexpr int kDx4[4] = {1, -1, 0, 0};
    static constexpr int kDy4[4] = {0, 0, 1, -1};
    const float step_m           = static_cast<float>(map_.resolution);

    while (!q.empty()) {
      const auto [cx, cy] = q.front();
      q.pop();
      const float cur_d = dist[static_cast<size_t>(cy) * static_cast<size_t>(W) + static_cast<size_t>(cx)];
      for (int k = 0; k < 4; ++k) {
        const int nx = cx + kDx4[k];
        const int ny = cy + kDy4[k];
        if (!map_.inBounds(nx, ny)) continue;
        const size_t nidx = static_cast<size_t>(ny) * static_cast<size_t>(W) + static_cast<size_t>(nx);
        if (std::isfinite(dist[nidx])) continue;
        if (!isFreeCell(map_.data[nidx])) continue;
        const Eigen::Vector2d wp = map_.gridToWorld(nx, ny);
        if (!isTerrainTraversable(wp.x(), wp.y())) continue;
        dist[nidx] = cur_d + step_m;
        q.push({nx, ny});
      }
    }
    return dist;
  }

  void splitOversizedCluster(const std::vector<std::pair<int, int>>& cluster,
                             std::vector<std::vector<std::pair<int, int>>>& out) const {
    if (cluster.empty()) return;
    if (cfg_.max_cluster_diameter_m <= 0.0 ||
        static_cast<int>(cluster.size()) < cfg_.min_frontier_cells * 2) {
      out.push_back(cluster);
      return;
    }

    int min_x = cluster[0].first, max_x = cluster[0].first;
    int min_y = cluster[0].second, max_y = cluster[0].second;
    for (const auto& [gx, gy] : cluster) {
      min_x = std::min(min_x, gx);
      max_x = std::max(max_x, gx);
      min_y = std::min(min_y, gy);
      max_y = std::max(max_y, gy);
    }

    const double span_x = static_cast<double>(max_x - min_x) * map_.resolution;
    const double span_y = static_cast<double>(max_y - min_y) * map_.resolution;
    const double diag   = std::hypot(span_x, span_y);
    if (diag <= cfg_.max_cluster_diameter_m) {
      out.push_back(cluster);
      return;
    }

    const bool split_x = (span_x >= span_y);
    const int mid      = split_x ? (min_x + max_x) / 2 : (min_y + max_y) / 2;

    std::vector<std::pair<int, int>> left, right;
    left.reserve(cluster.size() / 2);
    right.reserve(cluster.size() / 2);
    for (const auto& cell : cluster) {
      const int v = split_x ? cell.first : cell.second;
      if (v <= mid) left.push_back(cell);
      else right.push_back(cell);
    }

    if (left.empty() || right.empty()) {
      out.push_back(cluster);
      return;
    }
    splitOversizedCluster(left, out);
    splitOversizedCluster(right, out);
  }

  void addBlacklist(double x, double y, double now_sec) {
    for (auto& e : blacklist_) {
      if (std::hypot(e.x - x, e.y - y) < cfg_.blacklist_radius_m * 0.5) {
        e.stamp_sec = now_sec;
        e.fail_count += 1;
        return;
      }
    }
    blacklist_.push_back(BlacklistEntry{x, y, now_sec, 1});
  }

  void pruneBlacklist(double now_sec) {
    if (cfg_.blacklist_expiry_sec <= 0.0) return;
    blacklist_.erase(
        std::remove_if(blacklist_.begin(), blacklist_.end(),
                       [&](const BlacklistEntry& e) {
                         return (now_sec - e.stamp_sec) > cfg_.blacklist_expiry_sec;
                       }),
        blacklist_.end());
  }

  bool isBlacklisted(double x, double y) const {
    for (const auto& e : blacklist_) {
      if (std::hypot(e.x - x, e.y - y) <= cfg_.blacklist_radius_m) {
        return true;
      }
    }
    return false;
  }

  StepResult finishExploration(const std::string& message) {
    state_ = ExplorerState::COMPLETED;
    active_goal_.reset();
    StepResult res;
    res.state         = state_;
    res.cancel_nav    = true;
    res.event_message = message;
    if (cfg_.auto_save_map && !save_map_triggered_) {
      res.trigger_save_map = true;
      save_map_triggered_  = true;
    }
    return res;
  }
};

}  // namespace slam_explorer::core
