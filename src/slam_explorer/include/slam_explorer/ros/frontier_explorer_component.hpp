#pragma once

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "extension_node/extension_node.hpp"
#include "slam_explorer/core/frontier_explorer_core.hpp"

namespace slam_explorer {

/**
 * @brief Thin ROS 2 ComposableNode plugin around slam_explorer::core::FrontierExplorerCore.
 *
 * Designed to plug cleanly into simple_slam's component_container_mt (or run standalone)
 * and drive mpc_navigation via /goal_pose and /planner/end while consuming simple_slam's
 * /map, /map_builder/global_map, and mpc_navigation's /global_path_planning/terrain_cost_map.
 */
class FrontierExplorer : public ext_rclcpp::ExtensionNode {
public:
  explicit FrontierExplorer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : ext_rclcpp::ExtensionNode("frontier_explorer", options),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    RCLCPP_INFO(this->get_logger(), "Starting slam_explorer::FrontierExplorer plugin...");

    // Frames & topics
    map_frame_              = param<std::string>("frontier_explorer.tf_frame.map_frame", "map");
    robot_frame_            = param<std::string>("frontier_explorer.tf_frame.robot_frame", "base_link");
    const auto map_topic    = param<std::string>("frontier_explorer.topic_name.map", "/map");
    const auto terrain_topic =
        param<std::string>("frontier_explorer.topic_name.terrain_cost_map", "/global_path_planning/terrain_cost_map");
    const auto global_cloud_topic =
        param<std::string>("frontier_explorer.topic_name.global_map", "/map_builder/global_map");
    const auto nav_status_topic = param<std::string>("frontier_explorer.topic_name.nav_status", "/mpc_nav/nav_status");
    const auto goal_topic       = param<std::string>("frontier_explorer.topic_name.goal", "/goal_pose");
    const auto status_topic     = param<std::string>("frontier_explorer.topic_name.status", "/slam_explorer/status");
    const auto marker_topic     = param<std::string>("frontier_explorer.topic_name.markers", "/slam_explorer/frontiers");
    const auto planner_end_srv  = param<std::string>("frontier_explorer.service_name.planner_end", "/planner/end");
    const auto save_map_srv     = param<std::string>("frontier_explorer.service_name.save_map", "/save_map");

    planning_rate_hz_ = std::max(0.2, param<double>("frontier_explorer.planning_rate_hz", 1.0));

    core::ExplorerConfig cfg;
    cfg.auto_start               = param<bool>("frontier_explorer.auto_start", true);
    cfg.return_to_home           = param<bool>("frontier_explorer.return_to_home", true);
    cfg.auto_save_map            = param<bool>("frontier_explorer.auto_save_map", false);
    cfg.free_threshold           = param<int>("frontier_explorer.map.free_threshold", 25);
    cfg.occupied_threshold       = param<int>("frontier_explorer.map.occupied_threshold", 65);
    cfg.obstacle_clearance_m     = param<double>("frontier_explorer.map.obstacle_clearance_m", 0.60);
    cfg.use_terrain_cost_map     = param<bool>("frontier_explorer.terrain.use_terrain_cost_map", true);
    cfg.max_terrain_cost         = param<int>("frontier_explorer.terrain.max_terrain_cost", 80);
    cfg.elevation_grid_res       = param<double>("frontier_explorer.terrain.elevation_grid_res", 0.5);
    cfg.max_elevation_jump       = param<double>("frontier_explorer.terrain.max_elevation_jump", 2.0);
    cfg.min_frontier_cells       = param<int>("frontier_explorer.frontier.min_cells", 6);
    cfg.min_frontier_length_m    = param<double>("frontier_explorer.frontier.min_length_m", 0.70);
    cfg.max_cluster_diameter_m   = param<double>("frontier_explorer.frontier.max_cluster_diameter_m", 4.5);
    cfg.min_goal_distance_m      = param<double>("frontier_explorer.frontier.min_goal_distance_m", 1.80);
    cfg.max_exploration_radius   = param<double>("frontier_explorer.frontier.max_exploration_radius", 0.0);
    cfg.require_reachability_bfs = param<bool>("frontier_explorer.frontier.require_reachability_bfs", true);
    cfg.goal_standoff_m          = param<double>("frontier_explorer.frontier.goal_standoff_m", 0.50);
    cfg.info_gain_radius_m       = param<double>("frontier_explorer.frontier.info_gain_radius_m", 3.0);
    cfg.min_unknown_area_m2      = param<double>("frontier_explorer.frontier.min_unknown_area_m2", 4.0);
    cfg.visited_record_step_m    = param<double>("frontier_explorer.visited.record_step_m", 1.0);
    cfg.visited_exclusion_radius_m = param<double>("frontier_explorer.visited.exclusion_radius_m", 2.2);
    cfg.visited_penalty_radius_m = param<double>("frontier_explorer.visited.penalty_radius_m", 5.0);
    cfg.weight_info              = param<double>("frontier_explorer.score.weight_info", 3.0);
    cfg.weight_distance          = param<double>("frontier_explorer.score.weight_distance", 0.35);
    cfg.weight_heading           = param<double>("frontier_explorer.score.weight_heading", 1.6);
    cfg.weight_terrain           = param<double>("frontier_explorer.score.weight_terrain", 1.5);
    cfg.weight_visited           = param<double>("frontier_explorer.score.weight_visited", 3.5);
    cfg.weight_hysteresis        = param<double>("frontier_explorer.score.weight_hysteresis", 1.5);
    cfg.hysteresis_radius_m      = param<double>("frontier_explorer.score.hysteresis_radius_m", 2.0);
    cfg.goal_reached_radius_m    = param<double>("frontier_explorer.progress.goal_reached_radius_m", 1.1);
    cfg.home_reached_radius_m    = param<double>("frontier_explorer.progress.home_reached_radius_m", 0.90);
    cfg.goal_timeout_sec         = param<double>("frontier_explorer.progress.goal_timeout_sec", 45.0);
    cfg.home_timeout_sec         = param<double>("frontier_explorer.progress.home_timeout_sec", 90.0);
    cfg.progress_timeout_sec     = param<double>("frontier_explorer.progress.progress_timeout_sec", 12.0);
    cfg.min_progress_m           = param<double>("frontier_explorer.progress.min_progress_m", 0.30);
    cfg.blacklist_radius_m       = param<double>("frontier_explorer.progress.blacklist_radius_m", 1.8);
    cfg.blacklist_expiry_sec     = param<double>("frontier_explorer.progress.blacklist_expiry_sec", 180.0);
    cfg.no_frontier_confirm_count = param<int>("frontier_explorer.progress.no_frontier_confirm_count", 3);
    cfg.enable_early_replan      = param<bool>("frontier_explorer.progress.enable_early_replan", true);
    cfg.early_replan_min_unknown_m2 = param<double>("frontier_explorer.progress.early_replan_min_unknown_m2", 2.5);
    cfg.enable_initial_kick      = param<bool>("frontier_explorer.init.enable_initial_kick", true);
    cfg.initial_map_wait_sec     = param<double>("frontier_explorer.init.initial_map_wait_sec", 3.0);
    cfg.initial_kick_distance_m  = param<double>("frontier_explorer.init.initial_kick_distance_m", 0.8);

    core_ = std::make_unique<core::FrontierExplorerCore>(cfg);

    // Publishers
    goal_pub_   = this->create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic, rclcpp::QoS(10));
    status_pub_ = this->create_publisher<std_msgs::msg::String>(status_topic, rclcpp::QoS(10));
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic, rclcpp::QoS(5));

    // Subscribers (disable intra-process for transient_local topics for rclcpp_components compatibility)
    rclcpp::SubscriptionOptions latched_sub_opts;
    latched_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    const auto latched_qos                  = rclcpp::QoS(1).transient_local().reliable();

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        map_topic, latched_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          core::OccupancyGrid2D g = fromRosGrid(*msg);
          std::lock_guard<std::mutex> lock(core_mutex_);
          core_->setMap(std::move(g));
        },
        latched_sub_opts);

    if (cfg.use_terrain_cost_map && !terrain_topic.empty()) {
      terrain_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
          terrain_topic, latched_qos,
          [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            core::OccupancyGrid2D g = fromRosGrid(*msg);
            std::lock_guard<std::mutex> lock(core_mutex_);
            core_->setTerrainCostMap(std::move(g));
          },
          latched_sub_opts);
    }

    if (!global_cloud_topic.empty()) {
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          global_cloud_topic, latched_qos,
          [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            auto pts = extractXyzPoints(*msg);
            std::lock_guard<std::mutex> lock(core_mutex_);
            core_->setElevationPoints(pts);
          },
          latched_sub_opts);
    }

    nav_status_sub_ = this->create_subscription<std_msgs::msg::String>(
        nav_status_topic, rclcpp::QoS(5),
        [this](const std_msgs::msg::String::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(core_mutex_);
          core_->setNavStatus(msg->data);
        });

    // Service clients
    planner_end_cli_ = this->create_client<std_srvs::srv::Trigger>(planner_end_srv);
    save_map_cli_    = this->create_client<std_srvs::srv::Trigger>(save_map_srv);

    // Control services
    start_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/slam_explorer/start",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
          std::lock_guard<std::mutex> lock(core_mutex_);
          core_->start();
          res->success = true;
          res->message = "Autonomous exploration started (" + core::to_string(core_->state()) + ").";
          RCLCPP_INFO(this->get_logger(), "%s", res->message.c_str());
        });

    pause_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/slam_explorer/pause",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
          {
            std::lock_guard<std::mutex> lock(core_mutex_);
            core_->pause();
          }
          callPlannerEnd();
          res->success = true;
          res->message = "Autonomous exploration paused.";
          RCLCPP_INFO(this->get_logger(), "%s", res->message.c_str());
        });

    stop_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/slam_explorer/stop",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
          {
            std::lock_guard<std::mutex> lock(core_mutex_);
            core_->stop();
          }
          callPlannerEnd();
          res->success = true;
          res->message = "Autonomous exploration stopped.";
          RCLCPP_INFO(this->get_logger(), "%s", res->message.c_str());
        });

    return_home_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/slam_explorer/return_home",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
          const double now_sec = this->now().seconds();
          std::lock_guard<std::mutex> lock(core_mutex_);
          if (core_->requestReturnHome(now_sec)) {
            res->success = true;
            res->message = "Returning to start pose.";
            RCLCPP_INFO(this->get_logger(), "%s", res->message.c_str());
          } else {
            res->success = false;
            res->message = "Home pose has not been recorded yet.";
          }
        });

    // Main planning timer
    const auto period_ms = std::chrono::milliseconds(static_cast<int>(1000.0 / planning_rate_hz_));
    timer_ = this->create_wall_timer(period_ms, [this]() { onTimer(); });

    RCLCPP_INFO(this->get_logger(),
                "FrontierExplorer ready (auto_start=%s, return_to_home=%s, terrain_fusion=%s, rate=%.1fHz)",
                cfg.auto_start ? "true" : "false", cfg.return_to_home ? "true" : "false",
                cfg.use_terrain_cost_map ? "true" : "false", planning_rate_hz_);
  }

  ~FrontierExplorer() override {
    if (rclcpp::ok()) {
      callPlannerEnd();
    }
  }

private:
  std::string map_frame_;
  std::string robot_frame_;
  double planning_rate_hz_ = 1.0;

  std::mutex core_mutex_;
  std::unique_ptr<core::FrontierExplorerCore> core_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr nav_status_sub_;

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr planner_end_cli_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr save_map_cli_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_home_srv_;

  rclcpp::TimerBase::SharedPtr timer_;

  static core::OccupancyGrid2D fromRosGrid(const nav_msgs::msg::OccupancyGrid& msg) {
    core::OccupancyGrid2D g;
    g.resolution = msg.info.resolution;
    g.width      = static_cast<int>(msg.info.width);
    g.height     = static_cast<int>(msg.info.height);
    g.origin_x   = msg.info.origin.position.x;
    g.origin_y   = msg.info.origin.position.y;
    g.data       = msg.data;
    return g;
  }

  static std::vector<Eigen::Vector3f> extractXyzPoints(const sensor_msgs::msg::PointCloud2& msg) {
    std::vector<Eigen::Vector3f> pts;
    const size_t n = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
    if (n == 0) return pts;
    pts.reserve(n);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> it_x(msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> it_y(msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> it_z(msg, "z");
      for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
        if (std::isfinite(*it_x) && std::isfinite(*it_y) && std::isfinite(*it_z)) {
          pts.emplace_back(*it_x, *it_y, *it_z);
        }
      }
    } catch (const std::exception&) {
      pts.clear();
    }
    return pts;
  }

  bool lookupRobotPose(core::Pose3D& pose_out) {
    try {
      if (!tf_buffer_.canTransform(map_frame_, robot_frame_, tf2::TimePointZero)) {
        return false;
      }
      const auto tf = tf_buffer_.lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
      pose_out.x    = tf.transform.translation.x;
      pose_out.y    = tf.transform.translation.y;
      pose_out.z    = tf.transform.translation.z;
      pose_out.yaw  = tf2::getYaw(tf.transform.rotation);
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  void callPlannerEnd() {
    if (!planner_end_cli_ || !planner_end_cli_->service_is_ready()) return;
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    planner_end_cli_->async_send_request(req);
  }

  void callSaveMap() {
    if (!save_map_cli_ || !save_map_cli_->service_is_ready()) {
      RCLCPP_WARN(this->get_logger(), "Service '/save_map' is not ready; skipping auto map save.");
      return;
    }
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    save_map_cli_->async_send_request(
        req, [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
          const auto resp = fut.get();
          if (resp->success) {
            RCLCPP_INFO(this->get_logger(), "Auto-saved map: %s", resp->message.c_str());
          } else {
            RCLCPP_ERROR(this->get_logger(), "Auto map save failed: %s", resp->message.c_str());
          }
        });
  }

  void publishGoal(const core::Pose3D& goal) {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp    = this->now();
    msg.header.frame_id = map_frame_;
    msg.pose.position.x = goal.x;
    msg.pose.position.y = goal.y;
    msg.pose.position.z = goal.z;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, goal.yaw);
    msg.pose.orientation = tf2::toMsg(q);
    goal_pub_->publish(msg);
  }

  void publishMarkers(const core::StepResult& res,
                      const std::optional<core::Pose3D>& home,
                      const std::optional<core::Pose3D>& active_goal,
                      const std::vector<core::BlacklistEntry>& blacklist) {
    if (!marker_pub_ || marker_pub_->get_subscription_count() == 0) return;

    visualization_msgs::msg::MarkerArray ma;
    const auto stamp = this->now();

    // Clear previous markers
    visualization_msgs::msg::Marker clear_m;
    clear_m.header.frame_id = map_frame_;
    clear_m.header.stamp    = stamp;
    clear_m.action          = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(clear_m);

    // 1. Frontier cells (cyan points) & candidate centroids (blue spheres)
    visualization_msgs::msg::Marker pts_m;
    pts_m.header.frame_id = map_frame_;
    pts_m.header.stamp    = stamp;
    pts_m.ns              = "frontier_cells";
    pts_m.id              = 1;
    pts_m.type            = visualization_msgs::msg::Marker::POINTS;
    pts_m.action          = visualization_msgs::msg::Marker::ADD;
    pts_m.scale.x         = 0.08;
    pts_m.scale.y         = 0.08;
    pts_m.color.r         = 0.1f;
    pts_m.color.g         = 0.85f;
    pts_m.color.b         = 1.0f;
    pts_m.color.a         = 0.85f;

    int mid = 10;
    for (const auto& f : res.frontiers) {
      for (const auto& p : f.cells_world) {
        geometry_msgs::msg::Point gp;
        gp.x = p.x();
        gp.y = p.y();
        gp.z = f.goal.z + 0.05;
        pts_m.points.push_back(gp);
      }

      visualization_msgs::msg::Marker cm;
      cm.header.frame_id = map_frame_;
      cm.header.stamp    = stamp;
      cm.ns              = "frontier_candidates";
      cm.id              = mid++;
      cm.type            = visualization_msgs::msg::Marker::SPHERE;
      cm.action          = visualization_msgs::msg::Marker::ADD;
      cm.pose.position.x = f.goal.x;
      cm.pose.position.y = f.goal.y;
      cm.pose.position.z = f.goal.z + 0.15;
      cm.pose.orientation.w = 1.0;
      cm.scale.x = cm.scale.y = cm.scale.z = 0.28;
      cm.color.r = 0.2f;
      cm.color.g = 0.5f;
      cm.color.b = 1.0f;
      cm.color.a = 0.85f;
      ma.markers.push_back(cm);
    }
    if (!pts_m.points.empty()) {
      ma.markers.push_back(pts_m);
    }

    // 2. Active goal (green arrow)
    if (active_goal.has_value()) {
      visualization_msgs::msg::Marker gm;
      gm.header.frame_id = map_frame_;
      gm.header.stamp    = stamp;
      gm.ns              = "active_goal";
      gm.id              = 2;
      gm.type            = visualization_msgs::msg::Marker::ARROW;
      gm.action          = visualization_msgs::msg::Marker::ADD;
      gm.pose.position.x = active_goal->x;
      gm.pose.position.y = active_goal->y;
      gm.pose.position.z = active_goal->z + 0.2;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, active_goal->yaw);
      gm.pose.orientation = tf2::toMsg(q);
      gm.scale.x          = 0.75;
      gm.scale.y          = 0.14;
      gm.scale.z          = 0.14;
      gm.color.r          = 0.1f;
      gm.color.g          = 0.95f;
      gm.color.b          = 0.25f;
      gm.color.a          = 0.95f;
      ma.markers.push_back(gm);
    }

    // 3. Home / start pose (yellow cylinder)
    if (home.has_value()) {
      visualization_msgs::msg::Marker hm;
      hm.header.frame_id    = map_frame_;
      hm.header.stamp       = stamp;
      hm.ns                 = "home_pose";
      hm.id                 = 3;
      hm.type               = visualization_msgs::msg::Marker::CYLINDER;
      hm.action             = visualization_msgs::msg::Marker::ADD;
      hm.pose.position.x    = home->x;
      hm.pose.position.y    = home->y;
      hm.pose.position.z    = home->z + 0.1;
      hm.pose.orientation.w = 1.0;
      hm.scale.x            = 0.5;
      hm.scale.y            = 0.5;
      hm.scale.z            = 0.15;
      hm.color.r            = 1.0f;
      hm.color.g            = 0.85f;
      hm.color.b            = 0.1f;
      hm.color.a            = 0.8f;
      ma.markers.push_back(hm);
    }

    // 4. Blacklisted areas (red translucent cylinders)
    int bid = 1000;
    for (const auto& b : blacklist) {
      visualization_msgs::msg::Marker bm;
      bm.header.frame_id    = map_frame_;
      bm.header.stamp       = stamp;
      bm.ns                 = "blacklist";
      bm.id                 = bid++;
      bm.type               = visualization_msgs::msg::Marker::CYLINDER;
      bm.action             = visualization_msgs::msg::Marker::ADD;
      bm.pose.position.x    = b.x;
      bm.pose.position.y    = b.y;
      bm.pose.position.z    = 0.05;
      bm.pose.orientation.w = 1.0;
      bm.scale.x            = 0.4;
      bm.scale.y            = 0.4;
      bm.scale.z            = 0.1;
      bm.color.r            = 1.0f;
      bm.color.g            = 0.2f;
      bm.color.b            = 0.2f;
      bm.color.a            = 0.7f;
      ma.markers.push_back(bm);
    }

    marker_pub_->publish(ma);
  }

  void onTimer() {
    core::Pose3D robot_pose;
    const bool has_tf = lookupRobotPose(robot_pose);

    core::StepResult res;
    std::optional<core::Pose3D> home;
    std::optional<core::Pose3D> active_goal;
    std::vector<core::BlacklistEntry> blacklist;

    {
      std::lock_guard<std::mutex> lock(core_mutex_);
      if (!has_tf) {
        std_msgs::msg::String st;
        st.data = core::to_string(core_->state());
        status_pub_->publish(st);
        if (core_->state() != core::ExplorerState::IDLE && core_->state() != core::ExplorerState::PAUSED) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                               "Waiting for TF transform %s -> %s...", map_frame_.c_str(), robot_frame_.c_str());
        }
        return;
      }

      const double now_sec = this->now().seconds();
      res                  = core_->step(robot_pose, now_sec);
      home                 = core_->homePose();
      active_goal          = core_->activeGoal();
      blacklist            = core_->blacklist();
    }

    std_msgs::msg::String st;
    st.data = core::to_string(res.state);
    status_pub_->publish(st);

    if (!res.event_message.empty()) {
      RCLCPP_INFO(this->get_logger(), "[%s] %s", st.data.c_str(), res.event_message.c_str());
    }

    if (res.publish_goal) {
      publishGoal(res.goal);
    }
    if (res.cancel_nav) {
      callPlannerEnd();
    }
    if (res.trigger_save_map) {
      callSaveMap();
    }

    publishMarkers(res, home, active_goal, blacklist);
  }
};

}  // namespace slam_explorer
