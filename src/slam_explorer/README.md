# slam_explorer

`simple_slam` の `component_container_mt` にプラグイン（`rclcpp_components::ComposableNode`）として着脱でき、`mpc_navigation` を使って自律的に地図を生成する **2D / 2.5D ハイブリッド・フロンティア探索パッケージ** です。

## 特徴

- **プラグイン設計 (`slam_explorer::FrontierExplorer`)**:
  - `simple_slam_container` に launch 引数（`enable_explorer:=true`）または `LoadComposableNodes` で動的ロード可能（単体起動も可）。
  - Pure C++17 コア（`include/slam_explorer/core/`、ROS 非依存）＋薄い ROS 2 コンポーネント層の2層構成。
- **2D / 2.5D ハイブリッド探索**:
  - `simple_slam` (`map_builder`) の `/map` (`OccupancyGrid`) から未知領域境界（フロンティア）を検出・クラスタリング。
  - `mpc_navigation` の `/global_path_planning/terrain_cost_map` を統合し、急斜面・段差・低オーバーハングを除外・ペナルティ評価。
  - `/map_builder/global_map` (3D 点群) から 2.5D 標高を推定し、起伏地形でも適切な 3D ゴール `z` を設定。
  - ロボット位置からの BFS 到達可能判定により、壁裏などの孤立未踏領域を自動除外。
- **自動帰還・リカバリ**:
  - 全フロンティア探索完了後、スタート地点へ自動帰還（`return_to_home: true`）して `simple_slam::LoopClosure` のループ閉じ込みを促進。
  - スタック検知・タイムアウト時は該当候補をブラックリスト化して次候補へ自動切替。
  - `auto_save_map: true` に設定すれば帰還完了時に `/save_map` を自動実行可能。

## 主な ROS 2 インターフェース

| 種別 | 名前 | 型 | 説明 |
| --- | --- | --- | --- |
| Sub | `/map` | `nav_msgs/msg/OccupancyGrid` | `simple_slam::MapBuilder` 2D 占有格子地図 |
| Sub | `/global_path_planning/terrain_cost_map` | `nav_msgs/msg/OccupancyGrid` | `mpc_navigation` 2.5D 地形コストマップ |
| Sub | `/map_builder/global_map` | `sensor_msgs/msg/PointCloud2` | 3D 地図点群（標高推定用） |
| Sub | `/mpc_nav/nav_status` | `std_msgs/msg/String` | ナビゲーション状態 |
| Pub | `/goal_pose` | `geometry_msgs/msg/PoseStamped` | 次の探索ゴール / 帰還ゴール |
| Pub | `/slam_explorer/status` | `std_msgs/msg/String` | `idle` / `initializing` / `exploring` / `returning_home` / `paused` / `completed` |
| Pub | `/slam_explorer/frontiers` | `visualization_msgs/msg/MarkerArray` | フロンティア候補・選択ゴール・ホーム・ブラックリストの可視化 |
| Srv | `/slam_explorer/start` | `std_srvs/srv/Trigger` | 探索開始 / 再開 |
| Srv | `/slam_explorer/pause` | `std_srvs/srv/Trigger` | 一時停止（`/planner/end` 呼び出し） |
| Srv | `/slam_explorer/stop` | `std_srvs/srv/Trigger` | 停止 & リセット |
| Srv | `/slam_explorer/return_home` | `std_srvs/srv/Trigger` | 手動でスタート地点へ帰還開始 |

## 起動例

```bash
# 1. nav11_bringup のプラグインとして一括起動 (シミュレーション例)
ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=true sim_world:=hilly_terrain mode:=slam enable_explorer:=true

# 2. 起動済みの simple_slam_container へ動的にプラグインをロード
ros2 launch slam_explorer slam_explorer.launch.py \
  load_into_container:=true target_container:=/simple_slam_container use_sim_time:=true

# 3. 探索の開始・一時停止・帰還・停止
ros2 service call /slam_explorer/start std_srvs/srv/Trigger "{}"
ros2 service call /slam_explorer/pause std_srvs/srv/Trigger "{}"
ros2 service call /slam_explorer/return_home std_srvs/srv/Trigger "{}"
ros2 service call /slam_explorer/stop std_srvs/srv/Trigger "{}"
```
