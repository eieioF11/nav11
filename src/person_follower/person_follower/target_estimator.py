"""Monocular pinhole 3D person localization and safe base_link follow-goal generation."""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

from person_follower.detector import Detection


@dataclass
class CameraIntrinsics:
    fx: float = 554.25
    fy: float = 554.25
    cx: float = 320.0
    cy: float = 240.0
    width: int = 640
    height: int = 480

    @classmethod
    def from_fov(cls, width: int, height: int, hfov_deg: float = 70.0) -> "CameraIntrinsics":
        hfov_rad = math.radians(max(20.0, min(140.0, hfov_deg)))
        fx = (0.5 * float(width)) / math.tan(0.5 * hfov_rad)
        return cls(fx=fx, fy=fx, cx=0.5 * float(width), cy=0.5 * float(height), width=width, height=height)


@dataclass
class FollowGoal:
    """Follow target pose in base_link frame."""

    should_move: bool
    should_stop: bool
    goal_x: float
    goal_y: float
    goal_z: float
    goal_yaw: float
    person_x: float
    person_y: float
    person_dist: float
    person_bearing: float


class TargetEstimator:
    """Estimates person (x, y) in base_link from monocular bbox and produces safe MPC local goals."""

    def __init__(
        self,
        person_height_m: float = 1.72,
        camera_x_m: float = 0.26,
        camera_y_m: float = 0.0,
        camera_z_m: float = 0.45,
        camera_pitch_rad: float = 0.0,
        min_range_m: float = 0.6,
        max_range_m: float = 10.0,
        follow_distance_m: float = 1.7,
        stop_deadband_m: float = 0.30,
        turn_in_place_angle_rad: float = 0.26,
        max_goal_step_m: float = 4.0,
        smoothing_alpha: float = 0.35,
    ) -> None:
        self.person_height_m = float(person_height_m)
        self.camera_x_m = float(camera_x_m)
        self.camera_y_m = float(camera_y_m)
        self.camera_z_m = float(camera_z_m)
        self.camera_pitch_rad = float(camera_pitch_rad)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)
        self.follow_distance_m = float(follow_distance_m)
        self.stop_deadband_m = float(stop_deadband_m)
        self.turn_in_place_angle_rad = float(turn_in_place_angle_rad)
        self.max_goal_step_m = float(max_goal_step_m)
        self.smoothing_alpha = float(max(0.05, min(1.0, smoothing_alpha)))

        self._filtered_xy: Optional[Tuple[float, float]] = None

    def reset_filter(self) -> None:
        self._filtered_xy = None

    def estimate_person_in_base_link(
        self,
        det: Detection,
        intrinsics: CameraIntrinsics,
        apply_smoothing: bool = True,
    ) -> Tuple[float, float, float]:
        """Return (x_base, y_base, range_m) of detected person in robot base_link frame.

        Camera optical frame: +Z forward, +X right, +Y down.
        Robot base_link frame: +X forward, +Y left, +Z up.
        """
        bh = max(8.0, det.height)
        z_height = (intrinsics.fy * self.person_height_m) / bh

        # Optional ground-plane fusion when bottom of bbox is clearly below horizon
        z_est = z_height
        dy_bottom = det.bottom_y - intrinsics.cy
        if dy_bottom > 10.0 and det.bottom_y < (intrinsics.height - 4):
            ray_angle = math.atan2(dy_bottom, intrinsics.fy) + self.camera_pitch_rad
            if ray_angle > 0.04:
                z_ground = self.camera_z_m / math.tan(ray_angle)
                if self.min_range_m <= z_ground <= self.max_range_m and abs(z_ground - z_height) < 0.65 * z_height:
                    z_est = 0.70 * z_height + 0.30 * z_ground

        z_est = max(self.min_range_m, min(self.max_range_m, z_est))

        # Horizontal lateral offset in optical frame (+right) -> base_link (+left)
        x_opt = ((det.cx - intrinsics.cx) / max(1.0, intrinsics.fx)) * z_est
        # Apply pitch tilt to forward distance
        forward_cam = z_est * math.cos(self.camera_pitch_rad)
        px = self.camera_x_m + forward_cam
        py = self.camera_y_m - x_opt

        if apply_smoothing:
            if self._filtered_xy is None:
                self._filtered_xy = (px, py)
            else:
                a = self.smoothing_alpha
                px = a * px + (1.0 - a) * self._filtered_xy[0]
                py = a * py + (1.0 - a) * self._filtered_xy[1]
                self._filtered_xy = (px, py)

        dist = math.hypot(px, py)
        return (px, py, dist)

    def compute_follow_goal(self, person_x: float, person_y: float) -> FollowGoal:
        """Compute safe follow target pose in base_link placed follow_distance_m in front of the person."""
        dist = math.hypot(person_x, person_y)
        bearing = math.atan2(person_y, person_x)

        # Person is already close enough
        if dist <= (self.follow_distance_m + self.stop_deadband_m):
            if abs(bearing) >= self.turn_in_place_angle_rad:
                # Rotate in place to keep the person centered in camera FOV without approaching closer
                return FollowGoal(
                    should_move=True,
                    should_stop=False,
                    goal_x=0.0,
                    goal_y=0.0,
                    goal_z=0.0,
                    goal_yaw=bearing,
                    person_x=person_x,
                    person_y=person_y,
                    person_dist=dist,
                    person_bearing=bearing,
                )
            return FollowGoal(
                should_move=False,
                should_stop=True,
                goal_x=0.0,
                goal_y=0.0,
                goal_z=0.0,
                goal_yaw=bearing,
                person_x=person_x,
                person_y=person_y,
                person_dist=dist,
                person_bearing=bearing,
            )

        # Stand off by follow_distance_m along robot -> person vector so MPC stays outside person's obstacle inflation
        travel_dist = min(self.max_goal_step_m, max(0.0, dist - self.follow_distance_m))
        ux = person_x / max(1e-6, dist)
        uy = person_y / max(1e-6, dist)
        gx = ux * travel_dist
        gy = uy * travel_dist

        return FollowGoal(
            should_move=True,
            should_stop=False,
            goal_x=gx,
            goal_y=gy,
            goal_z=0.0,
            goal_yaw=bearing,
            person_x=person_x,
            person_y=person_y,
            person_dist=dist,
            person_bearing=bearing,
        )
