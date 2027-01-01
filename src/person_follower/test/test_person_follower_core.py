"""Standalone unit tests for monocular person detector, tracker, and target estimator."""

import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from person_follower.detector import Detection, PersonDetector
from person_follower.target_estimator import CameraIntrinsics, TargetEstimator
from person_follower.tracker import MultiPersonTracker


def _draw_synthetic_person(img: np.ndarray, cx: int, bottom_y: int, height_px: int, jacket_bgr) -> None:
    """Render a synthetic upright humanoid silhouette (head, vivid jacket torso, dark legs)."""
    torso_h = int(0.38 * height_px)
    torso_w = int(0.24 * height_px)
    leg_h = int(0.45 * height_px)
    head_r = max(4, int(0.08 * height_px))

    leg_top = bottom_y - leg_h
    torso_top = leg_top - torso_h
    head_cy = torso_top - head_r - 2

    # Dark legs
    cv2.rectangle(img, (cx - torso_w // 3, leg_top), (cx - 2, bottom_y), (40, 40, 45), -1)
    cv2.rectangle(img, (cx + 2, leg_top), (cx + torso_w // 3, bottom_y), (40, 40, 45), -1)
    # Vivid jacket torso
    cv2.rectangle(img, (cx - torso_w // 2, torso_top), (cx + torso_w // 2, leg_top), jacket_bgr, -1)
    # Head
    cv2.circle(img, (cx, head_cy), head_r, (170, 200, 235), -1)


def test_detector_and_tracker_lock_with_bystander() -> None:
    det = PersonDetector(backend="sim_color", min_box_height_px=40)
    tracker = MultiPersonTracker(max_missed_frames=10, min_hits_to_lock=2)

    # Frame 1..3: orange target person centered at x=320, bystander on far left (blue)
    locked_id = None
    for step in range(4):
        img = np.full((480, 640, 3), 120, dtype=np.uint8)
        _draw_synthetic_person(img, 320 + step * 8, 430, 240, jacket_bgr=(25, 65, 240))   # Red-orange target
        _draw_synthetic_person(img, 100 + step * 25, 420, 180, jacket_bgr=(230, 90, 20))  # Blue bystander
        dets = det.detect(img)
        assert len(dets) >= 2, f"Expected >=2 detections, got {len(dets)}"
        tracks, locked = tracker.update(dets, now_sec=step * 0.1, bgr_image=img, image_width=640)
        if step >= 2:
            assert locked is not None, "Tracker should lock onto prominent centered person"
            if locked_id is None:
                locked_id = locked.track_id
            else:
                assert locked.track_id == locked_id, "Locked track ID must stay consistent"
            assert abs(locked.detection.cx - (320 + step * 8)) < 40.0

    # Simulate brief 2-frame occlusion of target while bystander stays visible
    for step in range(4, 6):
        img = np.full((480, 640, 3), 120, dtype=np.uint8)
        _draw_synthetic_person(img, 100 + step * 25, 420, 180, jacket_bgr=(230, 90, 20))
        dets = det.detect(img)
        _, locked = tracker.update(dets, now_sec=step * 0.1, bgr_image=img, image_width=640)
        assert locked is not None and locked.track_id == locked_id, "Should coast on locked ID during brief occlusion"
        assert locked.time_since_update > 0

    # Re-appear -> re-associate to same locked ID
    img = np.full((480, 640, 3), 120, dtype=np.uint8)
    _draw_synthetic_person(img, 360, 430, 240, jacket_bgr=(25, 65, 240))
    _draw_synthetic_person(img, 260, 420, 180, jacket_bgr=(230, 90, 20))
    dets = det.detect(img)
    _, locked = tracker.update(dets, now_sec=0.6, bgr_image=img, image_width=640)
    assert locked is not None and locked.track_id == locked_id and locked.time_since_update == 0


def test_monocular_estimator_and_follow_goal() -> None:
    intr = CameraIntrinsics(fx=554.0, fy=554.0, cx=320.0, cy=240.0, width=640, height=480)
    est = TargetEstimator(
        person_height_m=1.72,
        camera_x_m=0.25,
        camera_y_m=0.0,
        camera_z_m=0.45,
        camera_pitch_rad=0.0,
        follow_distance_m=1.7,
        stop_deadband_m=0.30,
        turn_in_place_angle_rad=0.26,
        smoothing_alpha=1.0,
    )

    # Person at ~4.0m straight ahead -> pixel height ~= fy * 1.72 / 4.0 ~= 238 px
    det_far = Detection(280.0, 140.0, 360.0, 378.0, 0.9)
    px, py, dist = est.estimate_person_in_base_link(det_far, intr, apply_smoothing=False)
    assert 3.4 < px < 4.8 and abs(py) < 0.25, f"Unexpected monocular estimate: ({px:.2f}, {py:.2f})"

    goal = est.compute_follow_goal(px, py)
    assert goal.should_move and not goal.should_stop
    assert abs((dist - math.hypot(goal.goal_x, goal.goal_y)) - 1.7) < 0.05

    # Person close and centered -> hold position
    goal_hold = est.compute_follow_goal(1.6, 0.05)
    assert goal_hold.should_stop and not goal_hold.should_move

    # Person close but off to the left -> rotate in place toward person without approaching
    goal_turn = est.compute_follow_goal(1.4, 0.9)
    assert goal_turn.should_move and goal_turn.goal_x == 0.0 and goal_turn.goal_y == 0.0 and goal_turn.goal_yaw > 0.4


if __name__ == "__main__":
    test_detector_and_tracker_lock_with_bystander()
    test_monocular_estimator_and_follow_goal()
    print("All person_follower core tests passed!")
