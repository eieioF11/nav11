# nav11

`simple_slam`・`simple_localization`・`mpc_navigation` を統合した ROS 2 (Jazzy) 自律移動ワークスペースです。  
実機運用とシミュレーション環境 (`ign_gazebo_sim` / `mpc_navigation` 3D Gazebo) を構築時に切り替えられ、Docker Compose でホストの `src/` をマウントしてビルド・実行できます。

## 構成

```text
nav11/
├── nav11.repos                  # 共通リポジトリ定義 (実機・シミュレーション共通)
├── nav11_sim.repos              # シミュレーション追加リポジトリ定義 (ign_gazebo_sim)
├── update.sh                    # 実機 / シミュレーション切り替え & リポジトリ同期スクリプト
├── Dockerfile                   # マルチターゲットイメージ (target: real / sim, ソース非内蔵)
├── docker-compose.yml           # ホスト src マウントによるビルド・実行定義
├── docker-compose.gpu.yml       # シミュレーション用 NVIDIA GPU オフロード override
├── ros_entrypoint.sh            # コンテナエントリポイント
└── src/
    ├── nav11_bringup/           # 統合 launch・パラメータ管理パッケージ (Git 管理対象)
    ├── slam_explorer/           # simple_slam 用 2D/2.5D 自動探索プラグイン (Git 管理対象)
    ├── person_follower/         # 単眼カメラ人追従 + ローカル MPC 障害物回避パッケージ (Git 管理対象)
    │   ├── config/
    │   │   ├── nav/             # mpc_navigation / twist_switcher パラメータ
    │   │   ├── slam/            # simple_slam 実機パラメータ
    │   │   ├── slam_sim/        # simple_slam シミュレーションパラメータ
    │   │   └── localization/    # simple_localization パラメータ
    │   └── launch/
    │       ├── autonomous_navigation.launch.py  # 統合起動 (use_sim で実機/シム切替)
    │       ├── slam.launch.py                   # SLAM バックエンド
    │       ├── localization.launch.py           # 自己位置推定バックエンド
    │       ├── navigation.launch.py             # MPC ナビゲーション
    │       └── sim.launch.py                    # シミュレーション起動
    └── (vcs でクローンされる各外部リポジトリ)
```

## 1. ワークスペースの構築（実機 / シミュレーション切り替え）

### 実機環境（デフォルト）

`nav11.repos` のみを取り込みます（既存の `src/ign_gazebo_sim` がある場合は `COLCON_IGNORE` を付与してビルド対象から除外します。完全に削除したい場合は `--clean-sim` を付けます）。

```bash
./update.sh --real
```

### シミュレーション環境

`nav11.repos` に加えて `nav11_sim.repos` (`ign_gazebo_sim` の `jazzy` ブランチ) を取り込みます。

```bash
./update.sh --sim
```

> ホストに指定した ROS 2 ディストリビューションが入っていない場合、`update.sh` はホスト側の `rosdep` を自動でスキップします。

### ROS 2 ディストリビューションの切り替え（Jazzy 以外を使う場合）

デフォルトは `ROS_DISTRO=jazzy` です。Humble / Kilted など別の ROS 2 ディストリビューションを使う場合は `ROS_DISTRO`（または `--distro`）を指定します。

```bash
# ワークスペース同期 (nav11.<distro>.repos や repos/nav11.<distro>.repos があれば優先読み込み、無ければ nav11.repos を使用)
./update.sh --sim --distro humble

# Docker ビルド & 実行 (イメージ名・ビルドボリュームも自動で distro ごとに分離されます)
ROS_DISTRO=humble docker compose run --rm build
ROS_DISTRO=humble docker compose up nav11

# シミュレーション (Humble 等で Gazebo パッケージ名が異なる場合は SIM_ROS_PACKAGES で上書き可能)
ROS_DISTRO=humble docker compose --profile sim run --rm build-sim
ROS_DISTRO=humble docker compose --profile sim up sim
```

---

## 2. ホスト環境でのビルド・実行（ROS 2 Jazzy）

ホスト OS (Ubuntu 24.04 + ROS 2 Jazzy) で直接ビルド・起動する手順です。

### 依存パッケージのインストール

`./update.sh` 実行時に `rosdep` が自動で実行されます。シミュレーション環境を使う場合は Gazebo 関連パッケージもインストールしてください。

```bash
# シミュレーション環境を使う場合の追加依存
sudo apt update && sudo apt install -y \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  libspdlog-dev
```

### ビルド

```bash
source /opt/ros/jazzy/setup.bash

# 実機モード (./update.sh --real 実行後) または シミュレーションモード (./update.sh --sim 実行後)
colcon build \
  --symlink-install \
  --parallel-workers 4 \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_TESTING=OFF \
    -DMPC_NAV_BUILD_TESTS=OFF \
    -DSIMPLE_LOC_BUILD_TESTS=OFF

source install/setup.bash
```

### 実機モードの起動

```bash
source install/setup.bash

# 3つの WebViewer を常時起動 (ブラウザから SLAM / Localization を開始)
ros2 launch nav11_bringup autonomous_navigation.launch.py use_sim:=false

# SLAM を初期自動起動して開始
ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=false mode:=slam \
  points_topic:=/velodyne_points imu_topic:=/witmotion/imu

# 事前地図を指定して Localization + Navigation を開始
ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=false mode:=localization \
  map_path:=~/map/<your_map_dir>/map.pcd
```

### シミュレーションモードの起動

```bash
source install/setup.bash

# デフォルト (hilly_terrain + 3つの WebViewer 常時起動)
ros2 launch nav11_bringup autonomous_navigation.launch.py use_sim:=true

# ワールドと初期モードを指定して起動
# sim_world: hilly_terrain (default) | forest_slam | rubicon_spot | mpc_3d
ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=true sim_world:=hilly_terrain mode:=slam

ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=true sim_world:=forest_slam mode:=slam

ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=true sim_world:=rubicon_spot mode:=slam

ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=true sim_world:=mpc_3d robot_type:=ugv mode:=slam

# 保存済みマップを使って Localization モードで起動
ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=true sim_world:=hilly_terrain mode:=localization \
  map_path:=~/map/<your_map_dir>/map.pcd

# Gazebo GUI なし（ヘッドレス）で起動
ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=true sim_world:=hilly_terrain mode:=slam headless:=true
```

---

## 3. Docker 環境でのビルド・実行（ホスト `src/` マウント）

ソースコードはイメージ内にコピー・ビルドせず、ホストの `./src` を `/ros2_ws/src` にマウントしてビルド・実行します。  
ビルド成果物 (`build/`, `install/`, `log/`) は実機用・シミュレーション用で別々の Docker ボリュームに永続化されます。また、`--symlink-install` でビルドするため、`src/nav11_bringup/launch/` や `src/nav11_bringup/config/` の編集は再ビルド不要で即時反映されます。

### 実機モード (`target: real`)

```bash
# 1. イメージ作成 & ワークスペースビルド
docker compose run --rm build

# 2. 自律移動スタック起動 (3つの WebViewer を常時起動)
docker compose up nav11

# 例: SLAM を初期自動起動して開始
MODE=slam POINTS_TOPIC=/velodyne_points IMU_TOPIC=/witmotion/imu docker compose up nav11

# 例: Localization を事前地図指定で開始
MODE=localization MAP_PATH=/root/map/<your_map_dir>/map.pcd docker compose up nav11

# インタラクティブシェル
docker compose run --rm shell
```

### シミュレーションモード (`--profile sim`, `target: sim`)

```bash
# 1. イメージ作成 & 全パッケージビルド (ign_gazebo_sim を含む)
docker compose --profile sim run --rm build-sim

# 2. GUI ありでシミュレーション + 自律移動を起動
xhost +local:docker
docker compose --profile sim up sim

# NVIDIA GPU を使う場合
docker compose -f docker-compose.yml -f docker-compose.gpu.yml --profile sim up sim

# ヘッドレス (GUI なし) で起動する場合
HEADLESS=true docker compose --profile sim up sim

# ワールド・初期モードを指定して起動する場合
# SIM_WORLD: hilly_terrain (default) | forest_slam | rubicon_spot | mpc_3d
SIM_WORLD=forest_slam MODE=slam docker compose --profile sim up sim
SIM_WORLD=rubicon_spot MODE=slam docker compose --profile sim up sim
SIM_WORLD=mpc_3d ROBOT_TYPE=ugv MODE=slam docker compose --profile sim up sim

# インタラクティブシェル (シミュレーション環境)
docker compose --profile sim run --rm shell-sim
```

### ビルド並列数の調整・クリーンビルド

```bash
# CPU/RAM に合わせて並列数を調整 (デフォルト: 2)
BUILD_JOBS=4 docker compose run --rm build
BUILD_JOBS=4 docker compose --profile sim run --rm build-sim

# ビルドボリュームを初期化したい場合
docker compose --profile sim down -v
```

---

## 4. Web Viewer アクセス

起動後、ブラウザから以下の URL にアクセスできます（左上メニューから相互切り替え可能、SLAM と Localization は排他制御されます）。

| モジュール | デフォルト URL | 用途 |
| --- | --- | --- |
| `simple_slam` | `http://localhost:8080` | 3D LIO-SLAM 操作・地図保存 (`./maps`)・rosbag (`./rosbags`) |
| `mpc_navigation` | `http://localhost:8081` | ゴール設定・2.5D TerrainMap・MPC 軌道表示・手動操作 |
| `simple_localization` | `http://localhost:8082` | 保存済み地図読込・初期位置推定 (PF)・自己位置推定 |

---

## 5. `nav11_bringup` の主な launch 引数

`ros2 launch nav11_bringup autonomous_navigation.launch.py` で直接起動する場合の主な引数です。

| 引数 | デフォルト | 説明 |
| --- | --- | --- |
| `use_sim` | `false` | `true` で Gazebo シミュレーションを同時起動 |
| `sim_world` | `hilly_terrain` | `hilly_terrain` / `forest_slam` / `rubicon_spot` / `mpc_3d` |
| `mode` | `none` | 初期起動バックエンド: `none` / `slam` / `localization` |
| `frontend` | `lio` | オドメトリフロントエンド: `lio` / `scan_matcher` |
| `robot_type` | `""` (自動) | `ugv` / `ackermann` / `quadruped` / `drone` |
| `planner_type` | `""` (YAML) | `ilqr` / `mppi` |
| `planar_mode` | `false` | 2D LiDAR 平面モード |
| `headless` | `false` | Gazebo ヘッドレスモード (`-s --headless-rendering`) |
| `points_topic` | 自動 | 実機: `/velodyne_points`, シム: `/sim/lidar/points` |
| `imu_topic` | 自動 | 実機: `/witmotion/imu`, シム: `/imu` |
| `map_path` | `""` | Localization 用の事前地図 (`.pcd` またはディレクトリ) |
| `enable_explorer` | `true` | `true` で `slam_explorer` プラグインを `simple_slam_container` に待機ロードし、Web Viewer 上部に「探索開始 / 探索停止」ボタンを表示 |
| `explorer_auto_start` | `false` | `true` にすると SLAM 起動と同時に探索を自動開始（`false` の場合は Web Viewer の「探索開始」ボタン押下で開始） |
| `explorer_return_to_home` | `true` | 探索完了後にスタート地点へ自動帰還し、ループ閉じ込みを促進 |
| `explorer_auto_save_map` | `false` | 探索・帰還完了時に `/save_map` を自動実行 |

---

## 6. 自動探索マッピング (`slam_explorer` プラグイン)

`slam_explorer` は `simple_slam` の `component_container_mt` にプラグイン (`slam_explorer::FrontierExplorer`) として着脱でき、`mpc_navigation` と連携して未知領域（フロンティア）を自律探索・自動地図生成します。探索完了後はスタート地点へ自動帰還してループ閉じ込みを促進します。

### 起動方法

#### A. Web Viewer (:8080) からボタンで探索開始・停止（おすすめ）

1. 通常通りシステムを起動し、`simple_slam` Web Viewer (`http://localhost:8080`) を開く
2. 画面上部の **`SLAM`** ボタン → `slam.launch.py` を **`Start SLAM`**（`slam_explorer` プラグインが待機状態でロードされます）
3. 画面上部に自動で現れる **`探索開始`** ボタンを押すと自動探索マッピングを開始（探索中は **`探索停止 (探索中)`** ボタンでいつでも即停止、**`⌂ 帰還`** ボタンでスタート地点へ帰還可能）
   - ※ 起動と同時に探索を開始したい場合は `slam_auto_explore.launch.py` を選んで起動することもできます。

#### B. コマンドラインから起動

```bash
# ホスト環境: シミュレーション + SLAM + 自動探索プラグインを一括起動
ros2 launch nav11_bringup autonomous_navigation.launch.py \
  use_sim:=true sim_world:=hilly_terrain mode:=slam enable_explorer:=true

# Docker 環境:
SIM_WORLD=hilly_terrain MODE=slam ENABLE_EXPLORER=true docker compose --profile sim up sim

# すでに起動している simple_slam_container に後からプラグインを動的ロードする場合
ros2 launch slam_explorer slam_explorer.launch.py \
  load_into_container:=true target_container:=/simple_slam_container use_sim_time:=true
```

### 実行中の操作（ROS 2 サービス）

```bash
ros2 service call /slam_explorer/start std_srvs/srv/Trigger "{}"        # 開始 / 再開
ros2 service call /slam_explorer/pause std_srvs/srv/Trigger "{}"        # 一時停止
ros2 service call /slam_explorer/return_home std_srvs/srv/Trigger "{}"  # 手動でスタート地点へ帰還
ros2 service call /slam_explorer/stop std_srvs/srv/Trigger "{}"         # 停止 & リセット
```

---

## 7. 単眼カメラ人追従 (`person_follower`)

単眼 RGB カメラによる人物検出・マルチ人トラッキング（カルマンフィルタ + HSV 外観 Re-ID + ターゲットロック）と、`mpc_navigation` のローカルプランナー（`mpc_path_planner` + `control`）を組み合わせて障害物を回避しながら人に追従します。  
ローカル MPC を `base_link` 基準で動作させるため **SLAM / Localization 未起動でも単体で動作** し、そのまま **`launch_slam:=true` で人に追従しながら SLAM 地図生成** を行うこともできます。

### シミュレーションでテスト（人が障害物の間を歩く専用ワールド）

```bash
# 1. SLAM / Localization なしで人追従のみテスト
ros2 launch nav11_bringup person_follow.launch.py use_sim:=true

# 2. 人に追従しながら simple_slam で地図作成 (WebViewer: http://localhost:8080)
ros2 launch nav11_bringup person_follow.launch.py use_sim:=true launch_slam:=true

# 3. 追従デバッグ映像の確認 (バウンディングボックス・Track ID・推定距離)
ros2 run rqt_image_view rqt_image_view /person_follower/debug_image
```

### 実機での起動

```bash
ros2 launch nav11_bringup person_follow.launch.py \
  use_sim:=false \
  image_topic:=/camera/image_raw \
  camera_info_topic:=/camera/camera_info \
  points_topic:=/velodyne_points \
  onnx_model_path:=/path/to/yolov8n.onnx  # 省略時は OpenCV HOG を使用
```

### 追従制御サービス

```bash
ros2 service call /person_follower/start std_srvs/srv/Trigger "{}"   # 追従開始
ros2 service call /person_follower/stop std_srvs/srv/Trigger "{}"    # 追従停止
ros2 service call /person_follower/relock std_srvs/srv/Trigger "{}"  # ターゲット再ロック
```
