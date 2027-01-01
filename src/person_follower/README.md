# person_follower

単眼 RGB カメラによる人物検出・マルチターゲットトラッキングと、`mpc_navigation` のローカルプランナー（`mpc_path_planner` + `control` + `twist_switcher`）を組み合わせた **障害物回避付き人追従パッケージ** です。

## 特徴

- **SLAM / Localization 不要で単独動作（同時 SLAM も可能）**:
  - ローカル MPC を `base_link` 座標系完結（`map_frame: "base_link"`）で動作させるため、`map` / `odom` TF が存在しない状態でも即座に動作します。
  - **人に追従しながら `simple_slam` を同時起動して地図を作成**しても TF が一切競合せず、ループ閉じ込みによる `map -> odom` ジャンプの影響も受けません。
- **単眼カメラ検出 + マルチ人トラッキング（ID 維持・ターゲットロック）**:
  - **検出バックエンド**: OpenCV DNN (`onnx_yolo`: YOLOv8n/v11n 等の `.onnx` 指定時) / OpenCV Built-in `HOG+SVM`（外部モデル不要）/ シミュレーション補助ハイブリッドを切り替え可能。
  - **トラッキング**: カルマンフィルタ + IoU/距離 + 胴体 HSV 外観特徴（Re-ID）によるマルチトラッキング。別人が横切っても元の追従対象をロックし続け、一時的な見失い時は短時間予測追従（Coasting）した上でタイムアウト時に安全停止します。
- **ローカル MPC による 2.5D/3D 障害物回避**:
  - 単眼ピンホール幾何で人の `base_link` 位置を推定し、人自身から `follow_distance`（デフォルト `1.7 m`）手前に安全追従ゴールを生成。
  - 途中の箱・柱・壁などは `mpc_path_planner` (`iLQR` / `MPPI` + `TerrainMap25D`) がリアルタイムに回避します。
- **歩行者入り Gazebo Harmonic シミュレーション環境付き**:
  - 単眼カメラ + 3D LiDAR + IMU 搭載 4WD UGV と、障害物の間を周回するターゲット歩行者 (`target_person`)・別ルート通行人 (`bystander_person`) を含む専用ワールド (`worlds/person_follow_world.sdf`) を同梱。

## 起動例

### 1. シミュレーション（SLAM / Localization なしで人追従のみテスト）

```bash
ros2 launch person_follower sim_person_follow.launch.py
```

### 2. シミュレーション（人に追従しながら `simple_slam` で自動地図生成）

```bash
ros2 launch person_follower sim_person_follow.launch.py launch_slam:=true
# ブラウザで http://localhost:8080 を開くと、追従しながら生成される 3D 地図を確認・保存できます
```

### 3. 実機（単眼カメラ + 3D LiDAR）

```bash
ros2 launch person_follower person_follow.launch.py \
  image_topic:=/camera/image_raw \
  camera_info_topic:=/camera/camera_info \
  pointcloud_topic:=/velodyne_points \
  onnx_model_path:=/path/to/yolov8n.onnx   # 省略時は OpenCV HOG を使用
```

### 4. 追従制御サービス・デバッグトピック

```bash
ros2 service call /person_follower/start std_srvs/srv/Trigger "{}"   # 追従開始
ros2 service call /person_follower/stop std_srvs/srv/Trigger "{}"    # 追従停止
ros2 service call /person_follower/relock std_srvs/srv/Trigger "{}"  # ターゲット再ロック

# デバッグ映像（バウンディングボックス・Track ID・推定距離・状態表示）
ros2 run rqt_image_view rqt_image_view /person_follower/debug_image
```
