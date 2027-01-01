"""Multi-person Kalman + IoU + HSV appearance (Re-ID) tracker with target locking."""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from person_follower.detector import Detection, compute_iou


def extract_torso_histogram(bgr: Optional[np.ndarray], det: Detection) -> Optional[np.ndarray]:
    """Extract normalized 2D Hue-Saturation histogram from the upper-torso crop for Re-ID."""
    if bgr is None or bgr.size == 0:
        return None
    h_img, w_img = bgr.shape[:2]
    bw = det.width
    bh = det.height
    x1 = int(np.clip(det.x1 + 0.22 * bw, 0, w_img - 1))
    x2 = int(np.clip(det.x2 - 0.22 * bw, x1 + 1, w_img))
    y1 = int(np.clip(det.y1 + 0.20 * bh, 0, h_img - 1))
    y2 = int(np.clip(det.y1 + 0.58 * bh, y1 + 1, h_img))
    crop = bgr[y1:y2, x1:x2]
    if crop.size == 0 or crop.shape[0] < 4 or crop.shape[1] < 4:
        return None

    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([0, 35, 35], dtype=np.uint8), np.array([180, 255, 255], dtype=np.uint8))
    hist = cv2.calcHist([hsv], [0, 1], mask, [16, 8], [0, 180, 0, 256])
    s = float(np.sum(hist))
    if s < 1e-3:
        hist = cv2.calcHist([hsv], [0, 1], None, [16, 8], [0, 180, 0, 256])
        s = float(np.sum(hist))
    if s < 1e-6:
        return None
    return (hist / s).astype(np.float32)


def histogram_distance(h1: Optional[np.ndarray], h2: Optional[np.ndarray]) -> float:
    """Bhattacharyya distance in [0, 1] (0 = identical appearance, 1 = completely different)."""
    if h1 is None or h2 is None:
        return 0.5
    return float(np.clip(cv2.compareHist(h1, h2, cv2.HISTCMP_BHATTACHARYYA), 0.0, 1.0))


@dataclass
class PersonTrack:
    """Kalman-filtered 2D track with appearance histogram."""

    track_id: int
    # State: [cx, cy, w, h, vx, vy, vw, vh]
    state: np.ndarray
    cov: np.ndarray
    score: float = 0.0
    hits: int = 1
    age: int = 1
    time_since_update: int = 0
    last_seen_sec: float = 0.0
    histogram: Optional[np.ndarray] = None
    source: str = "hog"
    world_pos: Optional[Tuple[float, float, float]] = None  # (x, y, dist) in base_link
    extra: Dict[str, float] = field(default_factory=dict)

    @property
    def bbox(self) -> Tuple[float, float, float, float]:
        cx, cy, w, h = float(self.state[0]), float(self.state[1]), max(4.0, float(self.state[2])), max(8.0, float(self.state[3]))
        return (cx - 0.5 * w, cy - 0.5 * h, cx + 0.5 * w, cy + 0.5 * h)

    @property
    def detection(self) -> Detection:
        x1, y1, x2, y2 = self.bbox
        return Detection(x1, y1, x2, y2, self.score, source=self.source)

    def predict(self, dt: float) -> None:
        dt = float(np.clip(dt, 0.01, 0.5))
        F = np.eye(8, dtype=np.float64)
        F[0, 4] = dt
        F[1, 5] = dt
        F[2, 6] = dt
        F[3, 7] = dt
        # Mild velocity damping during coasting so box doesn't run off-screen
        damping = 0.88 if self.time_since_update > 0 else 0.96
        F[4, 4] = damping
        F[5, 5] = damping
        F[6, 6] = 0.80
        F[7, 7] = 0.80

        Q = np.diag([25.0, 25.0, 16.0, 25.0, 120.0, 120.0, 40.0, 60.0]) * dt
        self.state = F @ self.state
        self.state[2] = max(8.0, self.state[2])
        self.state[3] = max(16.0, self.state[3])
        self.cov = F @ self.cov @ F.T + Q
        self.age += 1
        self.time_since_update += 1

    def update(self, det: Detection, now_sec: float, hist: Optional[np.ndarray] = None) -> None:
        z = np.array([det.cx, det.cy, det.width, det.height], dtype=np.float64)
        H = np.zeros((4, 8), dtype=np.float64)
        H[0, 0] = 1.0
        H[1, 1] = 1.0
        H[2, 2] = 1.0
        H[3, 3] = 1.0
        R = np.diag([25.0, 25.0, 36.0, 36.0])

        y = z - H @ self.state
        S = H @ self.cov @ H.T + R
        K = self.cov @ H.T @ np.linalg.inv(S)
        self.state = self.state + K @ y
        self.state[2] = max(8.0, self.state[2])
        self.state[3] = max(16.0, self.state[3])
        self.cov = (np.eye(8) - K @ H) @ self.cov

        self.score = 0.6 * det.score + 0.4 * self.score
        self.source = det.source
        self.hits += 1
        self.time_since_update = 0
        self.last_seen_sec = now_sec

        if hist is not None:
            if self.histogram is None:
                self.histogram = hist.copy()
            else:
                self.histogram = (0.85 * self.histogram + 0.15 * hist).astype(np.float32)


class MultiPersonTracker:
    """SORT-style tracker with HSV appearance Re-ID and automatic/manual target lock."""

    def __init__(
        self,
        max_missed_frames: int = 20,
        min_hits_to_lock: int = 3,
        match_cost_threshold: float = 0.72,
        reid_weight: float = 0.35,
        reid_reacquire_thresh: float = 0.38,
    ) -> None:
        self.max_missed_frames = int(max_missed_frames)
        self.min_hits_to_lock = int(min_hits_to_lock)
        self.match_cost_threshold = float(match_cost_threshold)
        self.reid_weight = float(reid_weight)
        self.reid_reacquire_thresh = float(reid_reacquire_thresh)

        self._next_id = 1
        self.tracks: List[PersonTrack] = []
        self.locked_track_id: Optional[int] = None
        self.locked_histogram: Optional[np.ndarray] = None
        self._last_time_sec: Optional[float] = None

    def reset_lock(self) -> None:
        self.locked_track_id = None
        self.locked_histogram = None

    def reset_all(self) -> None:
        self.tracks.clear()
        self.locked_track_id = None
        self.locked_histogram = None
        self._last_time_sec = None

    def update(
        self,
        detections: List[Detection],
        now_sec: float,
        bgr_image: Optional[np.ndarray] = None,
        image_width: int = 640,
    ) -> Tuple[List[PersonTrack], Optional[PersonTrack]]:
        """Predict existing tracks, associate detections, and maintain locked target."""
        dt = 0.1 if self._last_time_sec is None else max(0.01, now_sec - self._last_time_sec)
        self._last_time_sec = now_sec

        for tr in self.tracks:
            tr.predict(dt)

        det_hists = [extract_torso_histogram(bgr_image, d) for d in detections]

        matched_tracks: set = set()
        matched_dets: set = set()

        if self.tracks and detections:
            # Build pairwise association cost matrix
            n_t = len(self.tracks)
            n_d = len(detections)
            cost_pairs: List[Tuple[float, int, int]] = []

            for ti, tr in enumerate(self.tracks):
                tb = tr.bbox
                t_cx = 0.5 * (tb[0] + tb[2])
                t_cy = 0.5 * (tb[1] + tb[3])
                t_h = max(20.0, tb[3] - tb[1])
                for di, det in enumerate(detections):
                    iou = compute_iou(tb, det.as_xyxy())
                    center_dist = np.hypot(det.cx - t_cx, det.cy - t_cy) / (1.8 * t_h)
                    geom_cost = 0.65 * (1.0 - iou) + 0.35 * min(1.0, center_dist)
                    app_cost = histogram_distance(tr.histogram, det_hists[di])
                    total_cost = (1.0 - self.reid_weight) * geom_cost + self.reid_weight * app_cost
                    if total_cost <= self.match_cost_threshold:
                        cost_pairs.append((total_cost, ti, di))

            cost_pairs.sort(key=lambda x: x[0])
            for _, ti, di in cost_pairs:
                if ti in matched_tracks or di in matched_dets:
                    continue
                self.tracks[ti].update(detections[di], now_sec, det_hists[di])
                matched_tracks.add(ti)
                matched_dets.add(di)

        # Spawn new tracks for unmatched detections
        for di, det in enumerate(detections):
            if di in matched_dets:
                continue
            state = np.array([det.cx, det.cy, det.width, det.height, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
            cov = np.diag([40.0, 40.0, 40.0, 40.0, 200.0, 200.0, 100.0, 100.0])
            tr = PersonTrack(
                track_id=self._next_id,
                state=state,
                cov=cov,
                score=det.score,
                hits=1,
                age=1,
                time_since_update=0,
                last_seen_sec=now_sec,
                histogram=det_hists[di],
                source=det.source,
            )
            self._next_id += 1
            self.tracks.append(tr)

        # Prune stale tracks
        self.tracks = [tr for tr in self.tracks if tr.time_since_update <= self.max_missed_frames]

        # Maintain or select locked target
        locked = self._resolve_locked_target(image_width)
        return self.tracks, locked

    def _resolve_locked_target(self, image_width: int) -> Optional[PersonTrack]:
        if self.locked_track_id is not None:
            for tr in self.tracks:
                if tr.track_id == self.locked_track_id:
                    if tr.histogram is not None and tr.time_since_update == 0:
                        self.locked_histogram = tr.histogram.copy()
                    return tr
            # Locked track expired; attempt appearance Re-ID re-acquisition first
            if self.locked_histogram is not None:
                best_reid: Optional[PersonTrack] = None
                best_dist = self.reid_reacquire_thresh
                for tr in self.tracks:
                    if tr.hits < self.min_hits_to_lock or tr.time_since_update > 0:
                        continue
                    d = histogram_distance(self.locked_histogram, tr.histogram)
                    if d < best_dist:
                        best_dist = d
                        best_reid = tr
                if best_reid is not None:
                    self.locked_track_id = best_reid.track_id
                    return best_reid
            self.locked_track_id = None

        # Auto-lock onto the most prominent confirmed person near image center
        candidates = [tr for tr in self.tracks if tr.hits >= self.min_hits_to_lock and tr.time_since_update == 0]
        if not candidates:
            return None

        img_cx = 0.5 * float(max(1, image_width))

        def prominence(tr: PersonTrack) -> float:
            x1, y1, x2, y2 = tr.bbox
            bh = y2 - y1
            cx = 0.5 * (x1 + x2)
            center_bonus = 1.0 - min(1.0, abs(cx - img_cx) / max(1.0, img_cx))
            return bh * (0.6 + 0.4 * center_bonus) * (0.5 + 0.5 * tr.score)

        best = max(candidates, key=prominence)
        self.locked_track_id = best.track_id
        if best.histogram is not None:
            self.locked_histogram = best.histogram.copy()
        return best
