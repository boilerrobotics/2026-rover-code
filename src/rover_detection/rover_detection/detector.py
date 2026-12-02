"""ROS-independent YOLO + geometry helpers (shared by the ROS node and test_detection.py)."""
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
    def __init__(self, model_path, conf=0.25, device=None, imgsz=640):
        self.model = YOLO(model_path)
        self.names = self.model.names
        self.conf = conf
        self.device = device
        self.imgsz = imgsz

    def detect(self, frame):
        kwargs = dict(source=frame, conf=self.conf, imgsz=self.imgsz, verbose=False)
        if self.device is not None:
            kwargs["device"] = self.device
        dets = []
        for r in self.model.predict(**kwargs):
            for box, coords, conf in zip(r.boxes.xyxy.cpu().numpy(),
                                  r.boxes.cls.cpu().numpy(),
                                  r.boxes.conf.cpu().numpy()):
                x1, y1, x2, y2 = map(int, box)
                dets.append(Detection(self.names[int(coords)], int(coords), float(conf),
                                      (x1, y1, x2, y2), ((x1 + x2) // 2, (y1 + y2) // 2)))
        return dets


def approx_angle_deg(obj_width, img_width, fov_deg):
    """
    Steering angle offset, identical to the original test_detection.py:
    linear approximation, + = object is to the RIGHT of center, - = LEFT.
    """
    img_center_x = img_width // 2
    pixel_offset_x = obj_width - img_center_x
    return (pixel_offset_x / (img_width / 2.0)) * (fov_deg / 2.0)


def relative_distance(box, img_height):
    """Rough distance proxy, identical to the original: image height / box height."""
    x1, y1, x2, y2 = box
    return img_height / max(y2 - y1, 1)


def intrinsics_from_fov(width, height, hfov_deg):
    """Approximate pinhole intrinsics (fx, fy, cx, cy) for an uncalibrated webcam."""
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg / 2.0))
    return fx, fx, width / 2.0, height / 2.0


def sample_depth(depth_img, box, frame_shape, shrink=0.5):
    """
    Robust depth (meters) for a bounding box: median of valid pixels in the central
    `shrink` fraction of the box. Much more reliable than one center pixel, which is
    often NaN on the ZED (or lands on background for thin objects like a mallet).
    Handles depth images whose resolution differs from the color image.
    """
    if depth_img.dtype == np.uint16:  # some cameras publish 16UC1 millimeters
        depth_img = depth_img.astype(np.float32) / 1000.0

    sx = depth_img.shape[1] / frame_shape[1]
    sy = depth_img.shape[0] / frame_shape[0]
    x1, y1, x2, y2 = box
    mx, my = (x2 - x1) * (1 - shrink) / 2, (y2 - y1) * (1 - shrink) / 2
    ix1, ix2 = int((x1 + mx) * sx), int(math.ceil((x2 - mx) * sx))
    iy1, iy2 = int((y1 + my) * sy), int(math.ceil((y2 - my) * sy))
    ix2, iy2 = max(ix2, ix1 + 1), max(iy2, iy1 + 1)

    patch = depth_img[max(iy1, 0):iy2, max(ix1, 0):ix2]
    vals = patch[np.isfinite(patch) & (patch > 0)]
    return float(np.median(vals)) if vals.size else float("nan")


def annotate(frame, dets, texts, fps=None):
    """Same drawing as the original: center line, boxes, center dots, labels, FPS."""
    img = frame.copy()
    h, w = img.shape[:2]
    cv2.line(img, (w // 2, 0), (w // 2, h), (255, 0, 0), 1)
    for d, text in zip(dets, texts):
        x1, y1, x2, y2 = d.box
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(img, d.center, 5, (0, 0, 255), -1)
        cv2.putText(img, text, (x1, max(y1 - 10, 15)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
    if fps is not None:
        cv2.putText(img, f"FPS: {fps:.1f}", (20, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
    return img
