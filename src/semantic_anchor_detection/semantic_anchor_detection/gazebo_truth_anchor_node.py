import math
import copy
from pathlib import Path

import numpy as np
import rclpy
import yaml
from airport_inspection_msgs.msg import SemanticAnchor, SemanticAnchorArray
from geometry_msgs.msg import Point, Pose
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quaternion(yaw):
    q = [0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)]
    return q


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


class GazeboTruthAnchorNode(Node):
    def __init__(self):
        super().__init__("gazebo_truth_anchor_node")
        self.declare_parameter("experiment_config", "")
        self.declare_parameter("sensor_topics", "")
        self.declare_parameter("publish_rate_hz", 5.0)

        experiment_config = self.get_parameter("experiment_config").value
        sensor_topics = self.get_parameter("sensor_topics").value
        self.objects = self._load_objects(experiment_config)
        topics, frames = self._load_topics(sensor_topics)
        self.map_frame = frames.get("map", "map")
        self.camera_frame = frames.get("camera", "3d_camera_link")
        camera_info_topic = topics.get("camera_info", "/camera/camera_info")

        self.camera_info = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, camera_info_topic, self._camera_info_cb, 10)
        self.anchor_pub = self.create_publisher(SemanticAnchorArray, "/semantic_anchors", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/semantic_anchor_markers", 10)

        period = 1.0 / float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(period, self._publish)
        self.get_logger().info(f"Loaded {len(self.objects)} truth semantic anchors")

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

    def _box_corners(self, obj):
        pose = obj["pose"]
        size = obj["size"]
        center = np.array([float(pose["x"]), float(pose["y"]), float(pose.get("z", 0.0))])
        yaw = float(pose.get("yaw", 0.0))
        rot = quaternion_matrix(yaw_to_quaternion(yaw))
        half = np.array([float(size["x"]), float(size["y"]), float(size["z"])]) * 0.5
        corners = []
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                for sz in (-1.0, 1.0):
                    local = np.array([sx * half[0], sy * half[1], sz * half[2]])
                    corners.append(center + rot @ local)
        return corners

    def _transform_map_to_camera(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.camera_frame, self.map_frame, rclpy.time.Time())
        except TransformException:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        rot = quaternion_matrix([q.x, q.y, q.z, q.w])
        trans = np.array([t.x, t.y, t.z])
        return rot, trans

    def _project_bbox(self, obj):
        if self.camera_info is None:
            return self._fallback_bbox(obj)
        transform = self._transform_map_to_camera()
        if transform is None:
            return self._fallback_bbox(obj)

        rot, trans = transform
        k = self.camera_info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        width = int(self.camera_info.width)
        height = int(self.camera_info.height)
        pixels = []
        for corner in self._box_corners(obj):
            p = rot @ corner + trans
            forward = p[0]
            if forward <= 0.05:
                continue
            u = fx * (-p[1] / forward) + cx
            v = fy * (-p[2] / forward) + cy
            pixels.append((u, v))
        if not pixels:
            return self._fallback_bbox(obj)

        xs = [p[0] for p in pixels]
        ys = [p[1] for p in pixels]
        x0 = max(0, min(width - 1, int(min(xs))))
        y0 = max(0, min(height - 1, int(min(ys))))
        x1 = max(0, min(width - 1, int(max(xs))))
        y1 = max(0, min(height - 1, int(max(ys))))
        if x1 <= x0 or y1 <= y0:
            return self._fallback_bbox(obj)
        return x0, y0, x1 - x0, y1 - y0

    def _fallback_bbox(self, obj):
        presets = {
            "tire": (250, 130, 170, 170),
            "wheel_chock": (260, 270, 120, 70),
            "landing_gear": (285, 70, 90, 210),
            "ground_line": (160, 300, 320, 45),
            "global": (30, 40, 580, 390),
        }
        return presets.get(obj.get("class_name", ""), (220, 140, 200, 160))

    def _publish(self):
        now = self.get_clock().now().to_msg()
        arr = SemanticAnchorArray()
        arr.header.stamp = now
        arr.header.frame_id = self.map_frame
        markers = MarkerArray()

        for idx, obj in enumerate(self.objects):
            anchor = SemanticAnchor()
            anchor.header = arr.header
            anchor.anchor_id = str(obj["anchor_id"])
            anchor.class_name = str(obj["class_name"])
            anchor.confidence = 1.0
            anchor.pose_map = self._pose_msg(obj)
            anchor.bbox_x, anchor.bbox_y, anchor.bbox_w, anchor.bbox_h = self._project_bbox(obj)
            anchor.source = "gazebo_truth_projection"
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
            marker.color.a = 0.45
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
            text.text = f"{anchor.anchor_id}:{anchor.class_name}"
            markers.markers.append(text)

        self.anchor_pub.publish(arr)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = GazeboTruthAnchorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
