"""ROS 2 node for monocular camera person detection, tracking, and local-MPC following."""

import json
import math
from typing import Optional

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from person_follower.detector import PersonDetector
from person_follower.target_estimator import CameraIntrinsics, TargetEstimator
from person_follower.tracker import MultiPersonTracker


def _image_msg_to_bgr(msg: Image) -> Optional[np.ndarray]:
    """Decode ROS 2 sensor_msgs/Image directly to OpenCV BGR without cv_bridge ABI dependency."""
    enc = msg.encoding.lower()
    h, w = int(msg.height), int(msg.width)
    if h <= 0 or w <= 0 or not msg.data:
        return None
    buf = np.frombuffer(msg.data, dtype=np.uint8)

    if enc == "bgr8":
        arr = buf.reshape((h, msg.step))[:, : w * 3].reshape((h, w, 3))
        return arr.copy()
    if enc == "rgb8":
        arr = buf.reshape((h, msg.step))[:, : w * 3].reshape((h, w, 3))
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if enc == "bgra8":
        arr = buf.reshape((h, msg.step))[:, : w * 4].reshape((h, w, 4))
        return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
    if enc == "rgba8":
        arr = buf.reshape((h, msg.step))[:, : w * 4].reshape((h, w, 4))
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
    if enc == "mono8":
        arr = buf.reshape((h, msg.step))[:, :w]
        return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
    if enc in ("yuyv", "yuv422_yuy2"):
        arr = buf.reshape((h, msg.step))[:, : w * 2].reshape((h, w, 2))
        return cv2.cvtColor(arr, cv2.COLOR_YUV2BGR_YUY2)
    return None


def _bgr_to_image_msg(bgr: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height = int(bgr.shape[0])
    msg.width = int(bgr.shape[1])
    msg.encoding = "bgr8"
    msg.is_bigendian = 0
    msg.step = int(bgr.shape[1] * 3)
    msg.data = bgr.tobytes()
    return msg


class PersonFollowerNode(Node):
    """Detects & tracks a person from monocular RGB and sends local base_link goals to mpc_path_planner."""

    def __init__(self) -> None:
        super().__init__("person_follower_node")

        # Topics & frames
        self.declare_parameter("robot_frame", "base_link")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("target_topic", "/person_follower/target_pose")
        self.declare_parameter("debug_image_topic", "/person_follower/debug_image")
        self.declare_parameter("debug_compressed_topic", "/person_follower/debug_image/compressed")
        self.declare_parameter("debug_jpeg_quality", 75)
        self.declare_parameter("marker_topic", "/person_follower/markers")
        self.declare_parameter("status_topic", "/person_follower/status")
        self.declare_parameter("info_topic", "/person_follower/info")
        self.declare_parameter("planner_end_service", "/planner/end")
        self.declare_parameter("twist_switch_topic", "/twist_bridge/switch")
        self.declare_parameter("auto_cmd_vel_topic", "/auto/cmd_vel")

        # Behavior
        self.declare_parameter("auto_start", True)
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("process_rate_hz", 12.0)
        self.declare_parameter("lost_coast_sec", 1.2)
        self.declare_parameter("lost_stop_sec", 2.5)
        self.declare_parameter("default_hfov_deg", 70.0)

        # Detector parameters
        self.declare_parameter("detector.backend", "auto")
        self.declare_parameter("detector.onnx_model_path", "")
        self.declare_parameter("detector.conf_threshold", 0.40)
        self.declare_parameter("detector.nms_iou_threshold", 0.45)
        self.declare_parameter("detector.input_size", 640)
        self.declare_parameter("detector.min_box_height_px", 36)
        self.declare_parameter("detector.hog_scale", 1.05)
        self.declare_parameter("detector.hog_hit_threshold", 0.0)
        self.declare_parameter("detector.enable_sim_color_fallback", False)

        # Tracker parameters
        self.declare_parameter("tracker.max_missed_frames", 20)
        self.declare_parameter("tracker.min_hits_to_lock", 3)
        self.declare_parameter("tracker.match_cost_threshold", 0.72)
        self.declare_parameter("tracker.reid_weight", 0.35)
        self.declare_parameter("tracker.reid_reacquire_thresh", 0.38)

        # Estimator & following parameters
        self.declare_parameter("estimator.person_height_m", 1.72)
        self.declare_parameter("estimator.camera_x_m", 0.26)
        self.declare_parameter("estimator.camera_y_m", 0.0)
        self.declare_parameter("estimator.camera_z_m", 0.45)
        self.declare_parameter("estimator.camera_pitch_rad", 0.0)
        self.declare_parameter("estimator.min_range_m", 0.6)
        self.declare_parameter("estimator.max_range_m", 10.0)
        self.declare_parameter("estimator.follow_distance_m", 1.7)
        self.declare_parameter("estimator.stop_deadband_m", 0.30)
        self.declare_parameter("estimator.turn_in_place_angle_rad", 0.26)
        self.declare_parameter("estimator.max_goal_step_m", 4.0)
        self.declare_parameter("estimator.smoothing_alpha", 0.35)

        self.robot_frame = self.get_parameter("robot_frame").value
        image_topic = self.get_parameter("image_topic").value
        cam_info_topic = self.get_parameter("camera_info_topic").value
        target_topic = self.get_parameter("target_topic").value
        debug_img_topic = self.get_parameter("debug_image_topic").value
        debug_comp_topic = self.get_parameter("debug_compressed_topic").value
        self.debug_jpeg_quality = int(np.clip(int(self.get_parameter("debug_jpeg_quality").value), 30, 95))
        marker_topic = self.get_parameter("marker_topic").value
        status_topic = self.get_parameter("status_topic").value
        info_topic = self.get_parameter("info_topic").value
        planner_end_srv = self.get_parameter("planner_end_service").value
        twist_switch_topic = self.get_parameter("twist_switch_topic").value
        self.auto_cmd_vel_topic = self.get_parameter("auto_cmd_vel_topic").value

        self.enabled = bool(self.get_parameter("auto_start").value)
        self.publish_debug_image = bool(self.get_parameter("publish_debug_image").value)
        self.min_frame_period = 1.0 / max(1.0, float(self.get_parameter("process_rate_hz").value))
        self.lost_coast_sec = float(self.get_parameter("lost_coast_sec").value)
        self.lost_stop_sec = float(self.get_parameter("lost_stop_sec").value)
        self.default_hfov_deg = float(self.get_parameter("default_hfov_deg").value)

        self.detector = PersonDetector(
            backend=self.get_parameter("detector.backend").value,
            onnx_model_path=self.get_parameter("detector.onnx_model_path").value,
            conf_threshold=self.get_parameter("detector.conf_threshold").value,
            nms_iou_threshold=self.get_parameter("detector.nms_iou_threshold").value,
            input_size=self.get_parameter("detector.input_size").value,
            min_box_height_px=self.get_parameter("detector.min_box_height_px").value,
            hog_scale=self.get_parameter("detector.hog_scale").value,
            hog_hit_threshold=self.get_parameter("detector.hog_hit_threshold").value,
            enable_sim_color_fallback=self.get_parameter("detector.enable_sim_color_fallback").value,
        )
        self.tracker = MultiPersonTracker(
            max_missed_frames=self.get_parameter("tracker.max_missed_frames").value,
            min_hits_to_lock=self.get_parameter("tracker.min_hits_to_lock").value,
            match_cost_threshold=self.get_parameter("tracker.match_cost_threshold").value,
            reid_weight=self.get_parameter("tracker.reid_weight").value,
            reid_reacquire_thresh=self.get_parameter("tracker.reid_reacquire_thresh").value,
        )
        self.estimator = TargetEstimator(
            person_height_m=self.get_parameter("estimator.person_height_m").value,
            camera_x_m=self.get_parameter("estimator.camera_x_m").value,
            camera_y_m=self.get_parameter("estimator.camera_y_m").value,
            camera_z_m=self.get_parameter("estimator.camera_z_m").value,
            camera_pitch_rad=self.get_parameter("estimator.camera_pitch_rad").value,
            min_range_m=self.get_parameter("estimator.min_range_m").value,
            max_range_m=self.get_parameter("estimator.max_range_m").value,
            follow_distance_m=self.get_parameter("estimator.follow_distance_m").value,
            stop_deadband_m=self.get_parameter("estimator.stop_deadband_m").value,
            turn_in_place_angle_rad=self.get_parameter("estimator.turn_in_place_angle_rad").value,
            max_goal_step_m=self.get_parameter("estimator.max_goal_step_m").value,
            smoothing_alpha=self.get_parameter("estimator.smoothing_alpha").value,
        )

        self.intrinsics: Optional[CameraIntrinsics] = None
        self._last_proc_sec: float = -1.0
        self._last_locked_seen_sec: float = -1.0
        self._nav_active: bool = False
        self._current_status: str = "searching" if self.enabled else "stopped"
        self._auto_mode_sent: bool = False
        self._global_cancelled: bool = False
        self._start_wall_sec: float = -1e9
        self._last_explorer_status: str = "idle"
        self._last_info_payload: dict = {
            "enabled": self.enabled,
            "status": self._current_status,
            "backend": self.detector.active_backend,
            "locked_id": -1,
            "track_count": 0,
            "target_dist_m": 0.0,
            "has_target": False,
        }

        # QoS for camera streams (works with both reliable and best-effort publishers)
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )

        # Publishers
        self.target_pub = self.create_publisher(PoseStamped, target_topic, 10)
        self.debug_img_pub = self.create_publisher(Image, debug_img_topic, 2)
        self.debug_comp_pub = self.create_publisher(CompressedImage, debug_comp_topic, 2)
        self.marker_pub = self.create_publisher(MarkerArray, marker_topic, 5)
        self.status_pub = self.create_publisher(String, status_topic, 10)
        self.info_pub = self.create_publisher(String, info_topic, 10)
        self.twist_switch_pub = self.create_publisher(String, twist_switch_topic, 10)

        # Subscribers
        self.img_sub = self.create_subscription(Image, image_topic, self._on_image, sensor_qos)
        self.cam_info_sub = self.create_subscription(CameraInfo, cam_info_topic, self._on_camera_info, sensor_qos)
        # Auto-yield to global goal / auto-explorer so target frames never conflict
        self.global_goal_sub = self.create_subscription(PoseStamped, "/goal_pose", self._on_external_goal, 10)
        self.explorer_status_sub = self.create_subscription(String, "/slam_explorer/status", self._on_explorer_status, 10)

        # Service clients & control services
        self.planner_end_cli = self.create_client(Trigger, planner_end_srv)
        self.sub_goal_end_cli = self.create_client(Trigger, "/mpc_nav/sub_goal_generator/end")
        self.global_planner_end_cli = self.create_client(Trigger, "/mpc_nav/global_path_planning/end")
        self.explorer_stop_cli = self.create_client(Trigger, "/slam_explorer/stop")
        self.start_srv = self.create_service(Trigger, "/person_follower/start", self._srv_start)
        self.stop_srv = self.create_service(Trigger, "/person_follower/stop", self._srv_stop)
        self.relock_srv = self.create_service(Trigger, "/person_follower/relock", self._srv_relock)

        # Watchdog timer in case camera stream pauses
        self.watchdog_timer = self.create_timer(0.5, self._on_watchdog)

        self.get_logger().info(
            f"person_follower_node ready (backend={self.detector.active_backend}, "
            f"image={image_topic}, target={target_topic}, frame={self.robot_frame}, "
            f"auto_start={self.enabled})"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _ensure_auto_mode(self) -> None:
        if not self._auto_mode_sent and self.twist_switch_pub is not None:
            msg = String()
            msg.data = self.auto_cmd_vel_topic
            self.twist_switch_pub.publish(msg)
            self._auto_mode_sent = True

    def _stop_mpc(self) -> None:
        if self._nav_active and self.planner_end_cli.service_is_ready():
            self.planner_end_cli.call_async(Trigger.Request())
        self._nav_active = False

    def _cancel_global_navigation(self) -> None:
        """Stop any active explorer / global path / sub-goal stream so base_link and map frames never fight."""
        for cli in (self.explorer_stop_cli, self.sub_goal_end_cli, self.global_planner_end_cli):
            if cli is not None and cli.service_is_ready():
                cli.call_async(Trigger.Request())
        self._global_cancelled = True

    def _yield_to_external_nav(self, reason: str) -> None:
        if not self.enabled:
            return
        self.enabled = False
        self._nav_active = False
        self.estimator.reset_filter()
        self._current_status = "stopped"
        self._publish_status_and_info()
        self.get_logger().info(f"Person follower auto-stopped ({reason}); yielding control to global navigation.")

    def _on_external_goal(self, _msg: PoseStamped) -> None:
        if not self.enabled:
            return
        if (self._now_sec() - self._start_wall_sec) < 0.5:
            return
        self._yield_to_external_nav("received /goal_pose")

    def _on_explorer_status(self, msg: String) -> None:
        st = (msg.data or "").strip().lower()
        prev = self._last_explorer_status
        self._last_explorer_status = st
        active_states = ("initializing", "exploring", "returning_home")
        if self.enabled and st in active_states and prev not in active_states:
            if (self._now_sec() - self._start_wall_sec) >= 1.0:
                self._yield_to_external_nav(f"slam_explorer entered '{st}'")

    def _publish_status_and_info(self) -> None:
        st = String()
        st.data = self._current_status
        self.status_pub.publish(st)

        self._last_info_payload["enabled"] = bool(self.enabled)
        self._last_info_payload["status"] = self._current_status
        self._last_info_payload["backend"] = self.detector.active_backend
        info_msg = String()
        info_msg.data = json.dumps(self._last_info_payload, separators=(",", ":"))
        self.info_pub.publish(info_msg)

    def _srv_start(self, _req, res):
        self.enabled = True
        self._auto_mode_sent = False
        self._global_cancelled = False
        self._start_wall_sec = self._now_sec()
        self._cancel_global_navigation()
        self._ensure_auto_mode()
        self._current_status = "searching"
        self._publish_status_and_info()
        res.success = True
        res.message = "Person follower started."
        self.get_logger().info(res.message)
        return res

    def _srv_stop(self, _req, res):
        self.enabled = False
        self._stop_mpc()
        self.estimator.reset_filter()
        self._current_status = "stopped"
        self._publish_status_and_info()
        res.success = True
        res.message = "Person follower stopped."
        self.get_logger().info(res.message)
        return res

    def _srv_relock(self, _req, res):
        self.tracker.reset_lock()
        self.estimator.reset_filter()
        self._last_info_payload["locked_id"] = -1
        self._last_info_payload["has_target"] = False
        self._publish_status_and_info()
        res.success = True
        res.message = "Target lock cleared; will lock onto next prominent person."
        self.get_logger().info(res.message)
        return res

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if len(msg.k) >= 9 and msg.k[0] > 1.0 and msg.k[4] > 1.0:
            self.intrinsics = CameraIntrinsics(
                fx=float(msg.k[0]),
                fy=float(msg.k[4]),
                cx=float(msg.k[2]),
                cy=float(msg.k[5]),
                width=int(msg.width),
                height=int(msg.height),
            )

    def _on_watchdog(self) -> None:
        if self.enabled:
            now_sec = self._now_sec()
            if self._last_proc_sec > 0.0 and (now_sec - self._last_proc_sec) > self.lost_stop_sec:
                self._stop_mpc()
                self._current_status = "no_image"
        self._publish_status_and_info()

    def _on_image(self, msg: Image) -> None:
        now_sec = self._now_sec()
        if self._last_proc_sec > 0.0 and (now_sec - self._last_proc_sec) < self.min_frame_period:
            return
        self._last_proc_sec = now_sec

        bgr = _image_msg_to_bgr(msg)
        if bgr is None:
            return

        h_img, w_img = bgr.shape[:2]
        intr = self.intrinsics or CameraIntrinsics.from_fov(w_img, h_img, self.default_hfov_deg)

        detections = self.detector.detect(bgr)
        tracks, locked = self.tracker.update(detections, now_sec, bgr_image=bgr, image_width=w_img)

        # Estimate base_link positions for all active tracks
        for tr in tracks:
            tr.world_pos = self.estimator.estimate_person_in_base_link(
                tr.detection, intr, apply_smoothing=(locked is not None and tr.track_id == locked.track_id)
            )

        follow_goal = None
        if not self.enabled:
            self._current_status = "stopped"
        elif locked is not None and locked.world_pos is not None:
            px, py, _ = locked.world_pos
            if locked.time_since_update == 0:
                self._last_locked_seen_sec = now_sec
                self._current_status = f"tracking:id={locked.track_id}"
                follow_goal = self.estimator.compute_follow_goal(px, py)
            else:
                lost_dur = now_sec - self._last_locked_seen_sec if self._last_locked_seen_sec > 0.0 else 999.0
                if lost_dur <= self.lost_coast_sec:
                    self._current_status = f"coasting:id={locked.track_id}"
                    follow_goal = self.estimator.compute_follow_goal(px, py)
                else:
                    self._current_status = "lost_waiting"
                    self._stop_mpc()
        else:
            lost_dur = now_sec - self._last_locked_seen_sec if self._last_locked_seen_sec > 0.0 else 999.0
            if lost_dur >= self.lost_stop_sec or self._last_locked_seen_sec < 0.0:
                self._stop_mpc()
                self.estimator.reset_filter()
            self._current_status = "searching"

        # Dispatch goal or safe stop to local MPC (mpc_path_planner + control)
        if follow_goal is not None:
            if follow_goal.should_move:
                if not self._global_cancelled:
                    self._cancel_global_navigation()
                self._ensure_auto_mode()
                self._publish_goal(follow_goal, msg.header.stamp)
                self._nav_active = True
            elif follow_goal.should_stop:
                self._stop_mpc()
                self._current_status = f"holding:id={locked.track_id}"

        self._last_info_payload = {
            "enabled": bool(self.enabled),
            "status": self._current_status,
            "backend": self.detector.active_backend,
            "locked_id": int(locked.track_id) if locked is not None else -1,
            "track_count": len(tracks),
            "target_dist_m": round(float(locked.world_pos[2]), 2)
            if (locked is not None and locked.world_pos is not None)
            else 0.0,
            "has_target": bool(locked is not None and locked.world_pos is not None),
        }
        self._publish_status_and_info()

        want_raw = self.publish_debug_image and self.debug_img_pub.get_subscription_count() > 0
        want_comp = self.publish_debug_image and self.debug_comp_pub.get_subscription_count() > 0
        if want_raw or want_comp:
            vis = self._render_debug_image(bgr, tracks, locked, follow_goal)
            if want_raw:
                self.debug_img_pub.publish(_bgr_to_image_msg(vis, msg.header))
            if want_comp:
                ok, enc = cv2.imencode(
                    ".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), self.debug_jpeg_quality]
                )
                if ok:
                    cmsg = CompressedImage()
                    cmsg.header = msg.header
                    cmsg.format = "jpeg"
                    cmsg.data = enc.tobytes()
                    self.debug_comp_pub.publish(cmsg)

        if self.marker_pub.get_subscription_count() > 0:
            self._publish_markers(tracks, locked, follow_goal, msg.header.stamp)

    def _publish_goal(self, goal, stamp) -> None:
        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = self.robot_frame
        ps.pose.position.x = float(goal.goal_x)
        ps.pose.position.y = float(goal.goal_y)
        ps.pose.position.z = float(goal.goal_z)
        half = 0.5 * float(goal.goal_yaw)
        ps.pose.orientation.z = math.sin(half)
        ps.pose.orientation.w = math.cos(half)
        self.target_pub.publish(ps)

    def _render_debug_image(self, bgr: np.ndarray, tracks, locked, follow_goal) -> np.ndarray:
        vis = bgr.copy()
        for tr in tracks:
            x1, y1, x2, y2 = [int(round(v)) for v in tr.bbox]
            is_locked = locked is not None and tr.track_id == locked.track_id
            color = (40, 235, 80) if is_locked else (235, 160, 40)
            if is_locked and tr.time_since_update > 0:
                color = (0, 210, 255)  # Coasting (yellow)
            thickness = 3 if is_locked else 2
            cv2.rectangle(vis, (x1, y1), (x2, y2), color, thickness)
            dist_txt = f"{tr.world_pos[2]:.2f}m" if tr.world_pos is not None else "?m"
            tag = f"{'LOCK ' if is_locked else ''}ID:{tr.track_id} {dist_txt} ({tr.score:.2f})"
            cv2.putText(
                vis,
                tag,
                (x1, max(18, y1 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                color,
                2,
                cv2.LINE_AA,
            )

        hud = f"State: {self._current_status} | Backend: {self.detector.active_backend}"
        if follow_goal is not None:
            hud += f" | Goal: ({follow_goal.goal_x:.2f}, {follow_goal.goal_y:.2f})m"
        cv2.rectangle(vis, (0, 0), (vis.shape[1], 30), (18, 22, 30), -1)
        cv2.putText(vis, hud, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 242, 250), 1, cv2.LINE_AA)
        return vis

    def _publish_markers(self, tracks, locked, follow_goal, stamp) -> None:
        ma = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.robot_frame
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)

        mid = 1
        for tr in tracks:
            if tr.world_pos is None:
                continue
            px, py, _ = tr.world_pos
            is_locked = locked is not None and tr.track_id == locked.track_id

            m = Marker()
            m.header.frame_id = self.robot_frame
            m.header.stamp = stamp
            m.ns = "tracked_persons"
            m.id = mid
            mid += 1
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(px)
            m.pose.position.y = float(py)
            m.pose.position.z = 0.85
            m.pose.orientation.w = 1.0
            m.scale.x = 0.45
            m.scale.y = 0.45
            m.scale.z = 1.70
            if is_locked:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.15, 0.95, 0.30, 0.85
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.95, 0.65, 0.15, 0.60
            ma.markers.append(m)

        if follow_goal is not None and follow_goal.should_move:
            gm = Marker()
            gm.header.frame_id = self.robot_frame
            gm.header.stamp = stamp
            gm.ns = "follow_goal"
            gm.id = 999
            gm.type = Marker.ARROW
            gm.action = Marker.ADD
            gm.pose.position.x = float(follow_goal.goal_x)
            gm.pose.position.y = float(follow_goal.goal_y)
            gm.pose.position.z = 0.25
            half = 0.5 * float(follow_goal.goal_yaw)
            gm.pose.orientation.z = math.sin(half)
            gm.pose.orientation.w = math.cos(half)
            gm.scale.x = 0.70
            gm.scale.y = 0.14
            gm.scale.z = 0.14
            gm.color.r, gm.color.g, gm.color.b, gm.color.a = 0.15, 0.80, 1.0, 0.95
            ma.markers.append(gm)

        self.marker_pub.publish(ma)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PersonFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
