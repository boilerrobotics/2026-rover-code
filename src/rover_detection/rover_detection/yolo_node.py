"""
YOLO object detection node — ROS 2 version of yolo_prototype/test_detection.py.

Output matches the original script exactly:
  - angle: linear approximation, + = object to the RIGHT, - = LEFT
  - relative distance: image height / box height
  - same on-image text, same console line per detection

Modes:
  - Webcam (use_depth=false): color image only; positions are NaN.
  - ZED (use_depth=true): also syncs depth and publishes each detection's 3D position
    relative to the left camera (REP-103, same as aruco_node).
"""
import math
import os
import time

os.environ.setdefault("YOLO_CONFIG_DIR", "/tmp/ultralytics")

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, qos_profile_system_default
from message_filters import Subscriber, ApproximateTimeSynchronizer
from cv_bridge import CvBridge
from geometry_msgs.msg import Polygon, Point32
from sensor_msgs.msg import Image, CameraInfo

from yolo_interfaces.msg import YoloDetections
from rover_detection.detector import (
    RoverDetector, annotate, approx_angle_deg, relative_distance, sample_depth,
)

NAN = float("nan")


class YoloNode(Node):
    def __init__(self):
        super().__init__("yolo_node")

        self.declare_parameter("model_path", "yolov8n.pt")
        self.declare_parameter("use_depth", False)
        self.declare_parameter("image_topic", "/zed/zed_node/rgb/color/rect/image")
        self.declare_parameter("depth_topic", "/zed/zed_node/depth/depth_registered")
        self.declare_parameter("camera_info_topic", "/camera_info")
        self.declare_parameter("conf", 0.25)        # same default as the original
        self.declare_parameter("img_size", 640)
        self.declare_parameter("device", "")       # "", "cpu", "0" (GPU)
        self.declare_parameter("fov", 60.0)        # same as the original --fov
        self.declare_parameter("sync_slop", 0.1)   # seconds
        self.declare_parameter("publish_annotated", True)

        p = lambda n: self.get_parameter(n).value
        self.use_depth = p("use_depth")
        self.image_topic = p("image_topic")
        self.depth_topic = p("depth_topic")
        self.sync_slop = p("sync_slop")
        self.fov = p("fov")
        self.publish_annotated = p("publish_annotated")

        self.get_logger().info(f"Loading YOLO model from: {p('model_path')}")
        self.detector = RoverDetector(p("model_path"), conf = p("conf"),
                                      device = p("device") or None, img_size = p("img_size"))
        self.get_logger().info(f"Loaded classes: {self.detector.names}")

        self.bridge = CvBridge()
        self.fx = self.fy = self.cx = self.cy = None   # only needed for ZED 3D positions
        self.prev_t = time.time()

        self.detections_pub = self.create_publisher(
            YoloDetections, "/yolo_detections", qos_profile_system_default)
        self.image_pub = self.create_publisher(Image, "/yolo/image", qos_profile_sensor_data)

        if self.use_depth:
            # Like aruco_node: need intrinsics before we can compute 3D positions
            self.get_logger().info("Depth mode: waiting for camera info...")
            self.camera_info_sub = self.create_subscription(
                CameraInfo, p("camera_info_topic"), self.camera_info_callback,
                qos_profile_sensor_data)
        else:
            self.get_logger().info("Webcam mode: no depth, positions will be NaN")
            self.create_subscription(Image, self.image_topic, self.image_callback,
                                     qos_profile_sensor_data)

    # ---------------- camera info (ZED only) ----------------
    def camera_info_callback(self, msg: CameraInfo):
        if msg.k[0] <= 0:
            self.get_logger().warn("CameraInfo has zero intrinsics", throttle_duration_sec=5.0)
            return
        self.fx, self.cx, self.fy, self.cy = msg.k[0], msg.k[2], msg.k[4], msg.k[5]
        self.get_logger().info(
            f"Intrinsics fx={self.fx:.1f} fy={self.fy:.1f} cx={self.cx:.1f} cy={self.cy:.1f}")
        self.destroy_subscription(self.camera_info_sub)
        self.initialize_depth_callbacks()

    def initialize_depth_callbacks(self):
        self.depth_sub = Subscriber(self, Image, self.depth_topic,
                                    qos_profile=qos_profile_sensor_data)
        self.image_sub = Subscriber(self, Image, self.image_topic,
                                    qos_profile=qos_profile_sensor_data)
        self.time_sync = ApproximateTimeSynchronizer(
            [self.depth_sub, self.image_sub], queue_size=5, slop=self.sync_slop)
        self.time_sync.registerCallback(self.depth_callback)

    # ---------------- image callbacks ----------------
    def image_callback(self, image: Image):
        frame = self.bridge.imgmsg_to_cv2(image, "bgr8")
        self.process(frame, None, image.header)

    def depth_callback(self, depth: Image, image: Image):
        frame = self.bridge.imgmsg_to_cv2(image, "bgr8")
        depth_img = self.bridge.imgmsg_to_cv2(depth, desired_encoding="passthrough")
        self.process(frame, depth_img, image.header)

    # ---------------- geometry ----------------
    def parse_point(self, pixel_x, pixel_y, depth):
        """Pixel (u, v) + depth -> 3D point relative to left camera, REP-103 (same as aruco_node)."""
        point = Point32()
        point.x = float(depth)
        point.y = float((self.cx - pixel_x) * depth / self.fx)
        point.z = float((self.cy - pixel_y) * depth / self.fy)
        return point

    @staticmethod
    def to_point(pixel_x, pixel_y):
        return Point32(x = float(pixel_x), y = float(pixel_y), z=0.0)

    # ---------------- main processing ----------------
    def process(self, frame, depth_img, header):
        img_height, img_width = frame.shape[:2]
        dets = self.detector.detect(frame)

        msg = YoloDetections()
        msg.header = header
        texts = []

        for d in dets:
            x1, y1, x2, y2 = d.box
            pixel_x, pixel_y = d.center

            # Same math as the original test_detection.py
            angle = approx_angle_deg(pixel_x, img_width, self.fov)
            rel_dist = relative_distance(d.box, img_height)

            position = Point32(x=NAN, y=NAN, z=NAN)
            if depth_img is not None:
                dist = sample_depth(depth_img, d.box, frame.shape)
                if math.isfinite(dist):
                    position = self.parse_point(pixel_x, pixel_y, dist)

            box = Polygon()
            for cu, cv_ in ((x1, y1), (x2, y1), (x2, y2), (x1, y2)):
                box.points.append(self.to_point(cu, cv_))

            msg.labels.append(d.label)
            msg.confidences.append(d.confidence)
            msg.positions.append(position)
            msg.bearings_deg.append(float(angle))
            msg.relative_distances.append(float(rel_dist))
            msg.bounding_boxes.append(box)
            msg.centers.append(self.to_point(pixel_x, pixel_y))

            # Same on-image label as the original
            texts.append(f"{d.label} {d.confidence:.2f} ({angle:+.1f} deg)")

            # Same console line as the original
            self.get_logger().info(
                f"[{d.label}] Conf: {d.confidence:.2f} | "
                f"Angle: {angle:+.1f}° | RelDist: {rel_dist:.2f}")

        self.detections_pub.publish(msg)

        now = time.time()
        fps = 1.0 / max(now - self.prev_t, 1e-5)
        self.prev_t = now

        if self.publish_annotated and self.image_pub.get_subscription_count() > 0:
            out = self.bridge.cv2_to_imgmsg(annotate(frame, dets, texts, fps), "bgr8")
            out.header = header
            self.image_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = YoloNode()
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