import copy
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from airport_inspection_msgs.msg import SemanticAnchor, SemanticAnchorArray
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quaternion(yaw):
    return [0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)]


def quaternion_matrix(q):
    x, y, z, w = q
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([
        [1.0 - yy - zz, xy - wz, xz + wy],
        [xy + wz, 1.0 - xx - zz, yz - wx],
        [xz - wy, yz + wx, 1.0 - xx - yy],
    ])


def clamp_int(v, lo, hi):
    return max(lo, min(hi, int(v)))


class SimpleVisionAnchorNode(Node):
    def __init__(self):
        super().__init__("simple_vision_anchor_node")
        self.declare_parameter("experiment_config", "")
        self.declare_parameter("sensor_topics", "")
        self.declare_parameter("publish_rate_hz", 5.0)
        self.declare_parameter("min_area_px", 80)

        experiment_config = self.get_parameter("experiment_config").value
        sensor_topics = self.get_parameter("sensor_topics").value
        self.objects = self._load_objects(experiment_config)
        topics, frames = self._load_topics(sensor_topics)
        self.map_frame = frames.get("map", "map")
        self.camera_frame = frames.get("camera", "3d_camera_link")
        image_topic = topics.get("image", "/camera/image_raw")
        camera_info_topic = topics.get("camera_info", "/camera/camera_info")

        self.bridge = CvBridge()
        self.latest_image = None
        self.camera_info = None
        self.last_boxes = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Image, image_topic, self._image_cb, 10)
        self.create_subscription(CameraInfo, camera_info_topic, self._camera_info_cb, 10)
        self.anchor_pub = self.create_publisher(SemanticAnchorArray, "/semantic_anchors", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/semantic_anchor_markers", 10)

        period = 1.0 / float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(period, self._publish)
        self.get_logger().info(f"Loaded {len(self.objects)} simple-vision semantic anchors")

    def _load_objects(self, path):
        if not path:
            raise RuntimeError("experiment_config parameter is required")
        data = yaml.safe_load(Path(path).read_text()) or {}
        return data.get("objects", [])

    def _load_topics(self, path):
        if not path:
            return {}, {}
        data = yaml.safe_load(Path(path).read_text()) or {}
        return data.get("topics", {}), data.get("frames", {})

    def _image_cb(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"Image conversion failed: {exc}")

    def _camera_info_cb(self, msg):
        self.camera_info = msg

    def _pose_msg(self, obj):
        pose_cfg = obj["pose"]
        pose = Pose()
        pose.position.x = float(pose_cfg["x"])
        pose.position.y = float(pose_cfg["y"])
        pose.position.z = float(pose_cfg.get("z", 0.0))
        q = yaw_to_quaternion(float(pose_cfg.get("yaw", 0.0)))
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
        return pose

    def _project_center(self, obj):
        if self.camera_info is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(self.camera_frame, self.map_frame, rclpy.time.Time())
        except TransformException:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        rot = quaternion_matrix([q.x, q.y, q.z, q.w])
        trans = np.array([t.x, t.y, t.z])
        pose = obj["pose"]
        point = np.array([float(pose["x"]), float(pose["y"]), float(pose.get("z", 0.0))])
        p = rot @ point + trans
        forward = p[0]
        if forward <= 0.05:
            return None
        k = self.camera_info.k
        u = k[0] * (-p[1] / forward) + k[2]
        v = k[4] * (-p[2] / forward) + k[5]
        return np.array([u, v])

    def _mask_for_class(self, image, class_name):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if class_name == "wheel_chock":
            mask = cv2.inRange(hsv, np.array([15, 70, 80]), np.array([45, 255, 255]))
        elif class_name == "ground_line":
            mask = cv2.inRange(hsv, np.array([0, 0, 165]), np.array([180, 70, 255]))
        elif class_name == "tire":
            mask = cv2.inRange(hsv, np.array([0, 0, 0]), np.array([180, 255, 55]))
        elif class_name == "landing_gear":
            low_sat = cv2.inRange(hsv, np.array([0, 0, 95]), np.array([180, 55, 210]))
            bright = cv2.inRange(gray, 105, 215)
            mask = cv2.bitwise_and(low_sat, bright)
        elif class_name == "global":
            mask = np.full(image.shape[:2], 255, dtype=np.uint8)
        else:
            mask = np.zeros(image.shape[:2], dtype=np.uint8)
        kernel = np.ones((3, 3), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        return mask

    def _components(self, mask, class_name):
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        height, width = mask.shape[:2]
        min_area = int(self.get_parameter("min_area_px").value)
        components = []
        for idx in range(1, count):
            x, y, w, h, area = stats[idx]
            if area < min_area:
                continue
            if class_name == "ground_line" and w < h * 2:
                continue
            if class_name == "landing_gear" and h < 20:
                continue
            x0 = clamp_int(x, 0, width - 1)
            y0 = clamp_int(y, 0, height - 1)
            w0 = clamp_int(w, 0, width - x0)
            h0 = clamp_int(h, 0, height - y0)
            if w0 <= 0 or h0 <= 0:
                continue
            components.append({
                "bbox": (x0, y0, w0, h0),
                "area": int(area),
                "center": np.array([x0 + w0 * 0.5, y0 + h0 * 0.5]),
            })
        components.sort(key=lambda c: c["area"], reverse=True)
        return components

    def _detections_by_class(self, image):
        detections = {}
        for class_name in sorted({str(obj["class_name"]) for obj in self.objects}):
            detections[class_name] = self._components(self._mask_for_class(image, class_name), class_name)
        return detections

    def _choose_detection(self, obj, detections, used):
        class_name = str(obj["class_name"])
        candidates = detections.get(class_name, [])
        available = [(idx, det) for idx, det in enumerate(candidates) if idx not in used.setdefault(class_name, set())]
        if not available:
            return None
        projected = self._project_center(obj)
        if projected is None:
            idx, det = max(available, key=lambda item: item[1]["area"])
        else:
            idx, det = min(available, key=lambda item: float(np.linalg.norm(item[1]["center"] - projected)))
        used[class_name].add(idx)
        return det["bbox"]

    def _anchor_box(self, obj, detections, used):
        box = self._choose_detection(obj, detections, used)
        anchor_id = str(obj["anchor_id"])
        if box is not None:
            self.last_boxes[anchor_id] = box
            return box, 0.85, "simple_vision_color"
        if anchor_id in self.last_boxes:
            return self.last_boxes[anchor_id], 0.45, "simple_vision_color_last"
        return (0, 0, 0, 0), 0.0, "simple_vision_color_missing"

    def _publish(self):
        if self.latest_image is None:
            return
        now = self.get_clock().now().to_msg()
        arr = SemanticAnchorArray()
        arr.header.stamp = now
        arr.header.frame_id = self.map_frame
        markers = MarkerArray()
        detections = self._detections_by_class(self.latest_image)
        used = {}

        for idx, obj in enumerate(self.objects):
            bbox, confidence, source = self._anchor_box(obj, detections, used)
            anchor = SemanticAnchor()
            anchor.header = arr.header
            anchor.anchor_id = str(obj["anchor_id"])
            anchor.class_name = str(obj["class_name"])
            anchor.confidence = float(confidence)
            anchor.pose_map = self._pose_msg(obj)
            anchor.bbox_x, anchor.bbox_y, anchor.bbox_w, anchor.bbox_h = bbox
            anchor.source = source
            arr.anchors.append(anchor)

            marker = Marker()
            marker.header = arr.header
            marker.ns = "semantic_anchors"
            marker.id = idx
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose = anchor.pose_map
            marker.scale.x = float(obj["size"]["x"])
            marker.scale.y = float(obj["size"]["y"])
            marker.scale.z = float(obj["size"]["z"])
            marker.color.a = 0.2 + 0.35 * float(confidence)
            marker.color.r = 0.1 if anchor.class_name != "wheel_chock" else 1.0
            marker.color.g = 0.8 if anchor.class_name == "ground_line" else 0.2
            marker.color.b = 1.0 if anchor.class_name == "landing_gear" else 0.1
            markers.markers.append(marker)

            text = Marker()
            text.header = arr.header
            text.ns = "semantic_anchor_labels"
            text.id = 1000 + idx
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose = copy.deepcopy(anchor.pose_map)
            text.pose.position.z += 0.7
            text.scale.z = 0.18
            text.color.a = 1.0
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.text = f"{anchor.anchor_id}:{anchor.class_name}:{source}"
            markers.markers.append(text)

        self.anchor_pub.publish(arr)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = SimpleVisionAnchorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
