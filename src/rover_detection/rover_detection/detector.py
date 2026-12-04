"""ROS-independent YOLO + geometry helpers 
   (shared by the ROS node and test_detection.py)."""
import math
from dataclasses import dataclass

import cv2
import numpy as np
from ultralytics import YOLO


@dataclass
class Detection:
    label: str
    class_id: int
    confidence: float
    box: tuple      # (x1, y1, x2, y2) pixels
    center: tuple   # (u, v) pixels


class RoverDetector:
    def __init__(self, model_path, conf = 0.25, device = None, img_size = 640):
        self.model = YOLO(model_path)
        self.names = self.model.names
        self.conf = conf
        self.device = device
        self.img_size = img_size

    def detect(self, frame):
        kwargs = {
            "source": frame,
            "conf": self.conf,
            "img_size": self.img_size, 
            "verbose": False
        }

        if self.device is not None:
            kwargs["device"] = self.device

        detects = []
        for res in self.model.predict(**kwargs):
            if res.boxes is None:
                continue

            boxes = res.boxes.xyxy.cpu().numpy()
            class_ids = res.boxes.cls.cpu().numpy()
            confidences = res.boxes.conf.cpu().numpy()

            for coords, class_id, confidence in zip(boxes, class_ids, confidences):
                x1, y1, x2, y2 = map(int, coords)
                class_id = int(class_id)
                detects.append(
                    Detection(
                        str(self.names[class_id]),
                        class_id, 
                        float(confidence),
                        (x1, y1, x2, y2),
                        ((x1 + x2) // 2, (y1 + y2) // 2)
                    )
                )
        return detects


def approx_angle_deg(obj_width, img_width, fov_deg):
    """
    Steering angle offset, identical to the original test_detection.py:
    linear approximation, + = object is to the RIGHT of center, - = LEFT.
    """
    if img_width <= 0:
        return float("nan")
    pixel_offset_x = obj_width - (img_width // 2)
    return (pixel_offset_x / (img_width / 2.0)) * (fov_deg / 2.0)


def relative_distance(box, img_height):
    """Rough distance proxy, identical to the original: image height / box height."""
    x1, y1, x2, y2 = box
    return float(img_height) / max(y2 - y1, 1)


def intrinsics_from_fov(width, height, hfov_deg):
    """Approximate pinhole intrinsics (fx, fy, cx, cy) for an uncalibrated webcam."""
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg / 2.0))
    return fx, fx, width / 2.0, height / 2.0


def sample_depth(depth_img, box, frame_shape, shrink = 0.5):
    """
    Robust depth (meters) for a bounding box: median of valid pixels in the central
    `shrink` fraction of the box. Much more reliable than one center pixel, which is
    often NaN on the ZED (or lands on background for thin objects like a mallet).
    Handles depth images whose resolution differs from the color image.
    """
    if depth_img is None or depth_img.size == 0:
        return float("nan")
    if depth_img.ndim != 2:
        raise ValueError(
            f"Expected a single-channel depth image, got shape {depth_img.shape}"
        )

    if not 0.0 < shrink <= 1.0:
        raise ValueError("Shrink must be greater than 0 and at most 1")

    if depth_img.dtype == np.uint16:  # some cameras publish 16UC1 millimeters
        depth_img = depth_img.astype(np.float32) / 1000.0
    elif not np.issubdtype(depth_img.dtype, np.floating):
        raise TypeError(
            f"Unsupported depth dtype {depth_img.dtype}; expected uint16 or floating point"
        )

    frame_h, frame_w = frame_shape[:2]
    depth_h, depth_w = depth_img.shape[:2]
    if frame_w <= 0 or frame_h <= 0:
        return float("nan")
    
    x1, y1, x2, y2 = box
    x1 = max(0, min(int(x1), frame_w - 1))
    y1 = max(0, min(int(y1), frame_h - 1))
    x2 = max(x1 + 1, min(int(x2), frame_w))
    y2 = max(y1 + 1, min(int(y2), frame_h))

    margin_x = (x2 - x1) * (1.0 - shrink) / 2.0
    margin_y = (y2 - y1) * (1.0 - shrink) / 2.0
    
    scale_x = depth_w / frame_w
    scale_y = depth_h / frame_h

    dx1 = max(0, min(int((x1 + margin_x) * scale_x), depth_w))
    dy1 = max(0, min(int((y1 + margin_y) * scale_y), depth_h))
    dx2 = max(0, min(int(math.ceil((x2 - margin_x) * scale_x)), depth_w))
    dy2 = max(0, min(int(math.ceil((y2 - margin_y) * scale_y)), depth_h))

    if dx2 <= dx1 or dy2 <= dy1:
        return float("nan")

    patch = depth_img[dy1:dy2, dx1:dx2]
    valid = patch[np.isfinite(patch) & (patch > 0.0)]
    return float(np.median(valid)) if valid.size else float("nan")

def annotate(frame, detects, texts, fps=None):
    """Same drawing as the original: center line, boxes, center dots, labels, FPS."""
    img = frame.copy()
    h, w = img.shape[:2]
    cv2.line(img, (w // 2, 0), (w // 2, h), (255, 0, 0), 1)
    for detect, text in zip(detects, texts):
        x1, y1, x2, y2 = detect.box
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(img, detect.center, 5, (0, 0, 255), -1)
        cv2.putText(
            img,
            text,
            (x1, max(y1 - 10, 15)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            2
        )
    if fps is not None:
        cv2.putText(
            img, 
            f"FPS: {fps:.1f}",
            (20, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 255),
            2
        )
    return img
