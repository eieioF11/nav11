"""Pluggable monocular person detectors (OpenCV DNN ONNX YOLO, HOG+SVM, and hybrid)."""

from dataclasses import dataclass
import os
from typing import List, Optional, Tuple

import cv2
import numpy as np


@dataclass
class Detection:
    """2D person bounding box in image pixel coordinates."""

    x1: float
    y1: float
    x2: float
    y2: float
    score: float
    source: str = "hog"

    @property
    def width(self) -> float:
        return max(1.0, self.x2 - self.x1)

    @property
    def height(self) -> float:
        return max(1.0, self.y2 - self.y1)

    @property
    def cx(self) -> float:
        return 0.5 * (self.x1 + self.x2)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y1 + self.y2)

    @property
    def bottom_y(self) -> float:
        return self.y2

    def as_xyxy(self) -> Tuple[float, float, float, float]:
        return (self.x1, self.y1, self.x2, self.y2)


def compute_iou(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> float:
    """Compute IoU between two (x1, y1, x2, y2) boxes."""
    ix1 = max(a[0], b[0])
    iy1 = max(a[1], b[1])
    ix2 = min(a[2], b[2])
    iy2 = min(a[3], b[3])
    iw = max(0.0, ix2 - ix1)
    ih = max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])
    area_b = max(0.0, b[2] - b[0]) * max(0.0, b[3] - b[1])
    denom = area_a + area_b - inter
    return inter / denom if denom > 1e-6 else 0.0


def nms_detections(detections: List[Detection], iou_thresh: float = 0.45) -> List[Detection]:
    """Greedy non-maximum suppression sorted by descending confidence."""
    if len(detections) <= 1:
        return list(detections)
    ordered = sorted(detections, key=lambda d: d.score, reverse=True)
    kept: List[Detection] = []
    while ordered:
        best = ordered.pop(0)
        kept.append(best)
        ordered = [
            d for d in ordered if compute_iou(best.as_xyxy(), d.as_xyxy()) < iou_thresh
        ]
    return kept


class PersonDetector:
    """Monocular RGB person detector supporting ONNX YOLO (OpenCV DNN), HOG+SVM, and hybrid."""

    def __init__(
        self,
        backend: str = "auto",
        onnx_model_path: str = "",
        conf_threshold: float = 0.40,
        nms_iou_threshold: float = 0.45,
        input_size: int = 640,
        min_box_height_px: int = 36,
        hog_scale: float = 1.05,
        hog_hit_threshold: float = 0.0,
        enable_sim_color_fallback: bool = False,
        sim_hsv_ranges: Optional[List[Tuple[Tuple[int, int, int], Tuple[int, int, int]]]] = None,
    ) -> None:
        self.requested_backend = (backend or "auto").strip().lower()
        self.onnx_model_path = os.path.expanduser(onnx_model_path.strip()) if onnx_model_path else ""
        self.conf_threshold = float(conf_threshold)
        self.nms_iou_threshold = float(nms_iou_threshold)
        self.input_size = int(input_size)
        self.min_box_height_px = int(min_box_height_px)
        self.hog_scale = float(hog_scale)
        self.hog_hit_threshold = float(hog_hit_threshold)
        self.enable_sim_color_fallback = bool(enable_sim_color_fallback)
        # Default HSV ranges target vivid jacket colors on simulated pedestrians (red/orange + blue)
        self.sim_hsv_ranges = sim_hsv_ranges or [
            ((0, 120, 70), (14, 255, 255)),
            ((168, 120, 70), (180, 255, 255)),
            ((98, 110, 60), (126, 255, 255)),
        ]

        self._net = None
        self._hog = cv2.HOGDescriptor()
        self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

        self.active_backend = "hog"
        if self.requested_backend in ("auto", "onnx_yolo") and self.onnx_model_path and os.path.isfile(self.onnx_model_path):
            self._net = cv2.dnn.readNetFromONNX(self.onnx_model_path)
            self._net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
            self._net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
            self.active_backend = "onnx_yolo"
        elif self.requested_backend == "sim_color":
            self.active_backend = "sim_color"
        else:
            self.active_backend = "hog_hybrid" if self.enable_sim_color_fallback else "hog"

    def detect(self, bgr_image: np.ndarray) -> List[Detection]:
        """Run person detection on a BGR OpenCV image."""
        if bgr_image is None or bgr_image.size == 0:
            return []

        if self._net is not None:
            return self._detect_onnx_yolo(bgr_image)

        if self.active_backend == "sim_color":
            return self._detect_sim_pedestrian(bgr_image)

        dets = self._detect_hog(bgr_image)
        if self.enable_sim_color_fallback:
            sim_dets = self._detect_sim_pedestrian(bgr_image)
            dets = nms_detections(dets + sim_dets, self.nms_iou_threshold)
        return dets

    def _detect_onnx_yolo(self, bgr: np.ndarray) -> List[Detection]:
        """Supports YOLOv8/YOLOv11 ONNX output shape (1, 4+C, N) and YOLOv5 (1, N, 5+C)."""
        h_img, w_img = bgr.shape[:2]
        size = self.input_size

        # Letterbox resize keeping aspect ratio
        scale = min(size / float(w_img), size / float(h_img))
        nw, nh = int(round(w_img * scale)), int(round(h_img * scale))
        resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((size, size, 3), 114, dtype=np.uint8)
        pad_x = (size - nw) // 2
        pad_y = (size - nh) // 2
        canvas[pad_y : pad_y + nh, pad_x : pad_x + nw] = resized

        blob = cv2.dnn.blobFromImage(canvas, 1.0 / 255.0, (size, size), swapRB=True, crop=False)
        self._net.setInput(blob)
        out = self._net.forward()
        if isinstance(out, (list, tuple)):
            out = out[0]
        arr = np.squeeze(out)
        if arr.ndim != 2:
            return []

        dets: List[Detection] = []
        # YOLOv8/11: (84, 8400) -> transpose to (8400, 84); YOLOv5: (25200, 85)
        if arr.shape[0] < arr.shape[1] and arr.shape[0] <= 128:
            arr = arr.T
            # Class 0 = COCO person
            scores = arr[:, 4]
            mask = scores >= self.conf_threshold
            for row in arr[mask]:
                cx, cy, bw, bh = row[0], row[1], row[2], row[3]
                conf = float(row[4])
                x1 = (cx - 0.5 * bw - pad_x) / scale
                y1 = (cy - 0.5 * bh - pad_y) / scale
                x2 = (cx + 0.5 * bw - pad_x) / scale
                y2 = (cy + 0.5 * bh - pad_y) / scale
                x1 = float(np.clip(x1, 0.0, w_img - 1))
                y1 = float(np.clip(y1, 0.0, h_img - 1))
                x2 = float(np.clip(x2, 0.0, w_img - 1))
                y2 = float(np.clip(y2, 0.0, h_img - 1))
                if (y2 - y1) >= self.min_box_height_px:
                    dets.append(Detection(x1, y1, x2, y2, conf, source="onnx_yolo"))
        else:
            # YOLOv5 format: [cx, cy, w, h, obj_conf, cls0, ...]
            obj_scores = arr[:, 4] * arr[:, 5]
            mask = obj_scores >= self.conf_threshold
            for row, conf in zip(arr[mask], obj_scores[mask]):
                cx, cy, bw, bh = row[0], row[1], row[2], row[3]
                x1 = (cx - 0.5 * bw - pad_x) / scale
                y1 = (cy - 0.5 * bh - pad_y) / scale
                x2 = (cx + 0.5 * bw - pad_x) / scale
                y2 = (cy + 0.5 * bh - pad_y) / scale
                x1 = float(np.clip(x1, 0.0, w_img - 1))
                y1 = float(np.clip(y1, 0.0, h_img - 1))
                x2 = float(np.clip(x2, 0.0, w_img - 1))
                y2 = float(np.clip(y2, 0.0, h_img - 1))
                if (y2 - y1) >= self.min_box_height_px:
                    dets.append(Detection(x1, y1, x2, y2, float(conf), source="onnx_yolo"))

        return nms_detections(dets, self.nms_iou_threshold)

    def _detect_hog(self, bgr: np.ndarray) -> List[Detection]:
        h_img, w_img = bgr.shape[:2]
        # Downscale very high-res images for real-time CPU speed
        scale = 1.0
        proc = bgr
        if w_img > 640:
            scale = 640.0 / float(w_img)
            proc = cv2.resize(bgr, (640, int(round(h_img * scale))), interpolation=cv2.INTER_LINEAR)

        rects, weights = self._hog.detectMultiScale(
            proc,
            hitThreshold=self.hog_hit_threshold,
            winStride=(8, 8),
            padding=(8, 8),
            scale=self.hog_scale,
        )

        dets: List[Detection] = []
        if len(rects) == 0:
            return dets

        for (rx, ry, rw, rh), w in zip(rects, weights):
            score = float(w[0]) if np.ndim(w) > 0 else float(w)
            # Map HOG SVM margin to [0, 1] via logistic function
            prob = 1.0 / (1.0 + float(np.exp(-1.5 * score)))
            if prob < self.conf_threshold:
                continue
            # Trim default HOG padding (~10% margins) for tighter person height estimation
            pad_w = 0.08 * rw
            pad_h = 0.06 * rh
            x1 = max(0.0, (rx + pad_w) / scale)
            y1 = max(0.0, (ry + pad_h) / scale)
            x2 = min(float(w_img - 1), (rx + rw - pad_w) / scale)
            y2 = min(float(h_img - 1), (ry + rh - pad_h) / scale)
            if (y2 - y1) >= self.min_box_height_px:
                dets.append(Detection(x1, y1, x2, y2, prob, source="hog"))

        return nms_detections(dets, self.nms_iou_threshold)

    def _detect_sim_pedestrian(self, bgr: np.ndarray) -> List[Detection]:
        """Auxiliary detector for Gazebo humanoid models with distinct jacket colors.

        Extracts torso blobs in configured HSV ranges and reconstructs the full-body
        bounding box (head + torso + legs) using humanoid proportions so monocular
        height-based distance estimation matches real human geometry (~1.72m).
        """
        h_img, w_img = bgr.shape[:2]
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

        dets: List[Detection] = []
        for low, high in self.sim_hsv_ranges:
            mask = cv2.inRange(hsv, np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < 120.0:
                    continue
                tx, ty, tw, th = cv2.boundingRect(cnt)
                if th < 14 or tw < 8:
                    continue
                aspect = float(th) / float(tw)
                # Upright human torso (jacket) aspect ratio filter (reject flat boxes/walls)
                if aspect < 0.75 or aspect > 3.2:
                    continue
                fill_ratio = area / float(max(1, tw * th))
                if fill_ratio < 0.35:
                    continue

                # Reconstruct full body box from torso (~38% of 1.72m body height):
                # head+neck above torso (~0.52 * th), legs below torso (~1.15 * th)
                full_y1 = max(0.0, float(ty) - 0.52 * float(th))
                full_y2 = min(float(h_img - 1), float(ty + th) + 1.15 * float(th))
                full_h = full_y2 - full_y1
                if full_h < self.min_box_height_px:
                    continue
                full_w = max(float(tw), 0.32 * full_h)
                cx = float(tx) + 0.5 * float(tw)
                full_x1 = max(0.0, cx - 0.5 * full_w)
                full_x2 = min(float(w_img - 1), cx + 0.5 * full_w)

                conf = float(np.clip(0.55 + 0.35 * min(1.0, fill_ratio), 0.5, 0.92))
                dets.append(Detection(full_x1, full_y1, full_x2, full_y2, conf, source="sim_color"))

        return nms_detections(dets, self.nms_iou_threshold)
