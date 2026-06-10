import copy
import math
import threading
from pathlib import Path

import cv2
import numpy as np
import rclpy
from airport_inspection_msgs.msg import SemanticAnchor, SemanticAnchorArray
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Pose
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


class YoloDepthAnchorNode(Node):
    def __init__(self):
        super().__init__("yolo_depth_anchor_node")
        self.declare_parameter("model_path", "")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("camera_frame", "3d_camera_link")
        self.declare_parameter("target_frame", "map")
        self.declare_parameter("publish_rate_hz", 5.0)
        self.declare_parameter("conf_threshold", 0.25)
        self.declare_parameter("class_filter", "tire")
        self.declare_parameter("projection_mode", "optical")
        self.declare_parameter("max_depth_m", 20.0)
        self.declare_parameter("min_depth_m", 0.05)
        self.declare_parameter("publish_debug_image", False)
        self.declare_parameter("max_anchors", 1)

        model_path = self.get_parameter("model_path").value
        if not model_path:
            raise RuntimeError("model_path parameter is required")
        model_path = str(Path(model_path).expanduser())

        self.image_topic = self.get_parameter("image_topic").value
        self.depth_topic = self.get_parameter("depth_topic").value
        self.camera_info_topic = self.get_parameter("camera_info_topic").value
        self.camera_frame = self.get_parameter("camera_frame").value
        self.target_frame = self.get_parameter("target_frame").value
        self.conf_threshold = float(self.get_parameter("conf_threshold").value)
        self.class_filter = self.get_parameter("class_filter").value
        self.projection_mode = self.get_parameter("projection_mode").value
        self.max_depth_m = float(self.get_parameter("max_depth_m").value)
        self.min_depth_m = float(self.get_parameter("min_depth_m").value)
        self.publish_debug_image = bool(self.get_parameter("publish_debug_image").value)
        self.max_anchors = int(self.get_parameter("max_anchors").value)
        if self.projection_mode not in ("optical", "x_forward"):
            raise RuntimeError("projection_mode must be 'optical' or 'x_forward'")

        self._model = None
        self._model_lock = threading.Lock()
        self._load_model(model_path)

        self.bridge = CvBridge()
        self.latest_image = None
        self.latest_depth = None
        self.latest_depth_stamp = None
        self.camera_info = None
        self.image_lock = threading.Lock()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Image, self.image_topic, self._image_cb, 10)
        self.create_subscription(Image, self.depth_topic, self._depth_cb, 10)
        self.create_subscription(CameraInfo, self.camera_info_topic, self._camera_info_cb, 10)

        self.declare_parameter("anchor_topic", "/raw_semantic_anchors")
        anchor_topic = self.get_parameter("anchor_topic").value
        self.anchor_pub = self.create_publisher(SemanticAnchorArray, anchor_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/semantic_anchor_markers", 10)
        self.debug_pub = None
        if self.publish_debug_image:
            self.debug_pub = self.create_publisher(Image, "/yolo_depth/debug_image", 10)

        period = 1.0 / float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(period, self._publish)
        self.get_logger().info(
            f"YOLO-depth node started: model={model_path}, "
            f"class={self.class_filter}, conf={self.conf_threshold}, "
            f"cam_frame={self.camera_frame}, target={self.target_frame}, "
            f"projection={self.projection_mode}"
        )

    def _load_model(self, path):
        def _do_load():
            try:
                from ultralytics import YOLO
                self._model = YOLO(path)
                self.get_logger().info(f"YOLO model loaded: {path}")
            except Exception as exc:
                self.get_logger().error(f"Failed to load YOLO model: {exc}")
                raise

        thread = threading.Thread(target=_do_load, daemon=True)
        thread.start()
        thread.join(timeout=60.0)
        if self._model is None:
            raise RuntimeError(f"YOLO model loading failed or timed out: {path}")

    def _image_cb(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            with self.image_lock:
                self.latest_image = image
        except Exception as exc:
            self.get_logger().warn(f"Image conversion failed: {exc}")

    def _depth_cb(self, msg):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1")
            with self.image_lock:
                self.latest_depth = depth
                self.latest_depth_stamp = msg.header.stamp
        except Exception as exc:
            self.get_logger().warn(f"Depth conversion failed: {exc}")

    def _camera_info_cb(self, msg):
        self.camera_info = msg

    def _sample_depth(self, depth, bbox):
        x, y, w, h = bbox
        if w <= 0 or h <= 0:
            return None
        crop_h_start = int(y + h * 0.35)
        crop_h_end = int(y + h * 0.65)
        crop_w_start = int(x + w * 0.35)
        crop_w_end = int(x + w * 0.65)
        crop_h_start = max(0, min(crop_h_start, depth.shape[0] - 1))
        crop_h_end = max(0, min(crop_h_end, depth.shape[0]))
        crop_w_start = max(0, min(crop_w_start, depth.shape[1] - 1))
        crop_w_end = max(0, min(crop_w_end, depth.shape[1]))
        if crop_h_end <= crop_h_start or crop_w_end <= crop_w_start:
            return None
        region = depth[crop_h_start:crop_h_end, crop_w_start:crop_w_end]
        valid = region[
            (region > self.min_depth_m)
            & (region < self.max_depth_m)
            & np.isfinite(region)
            & (region > 0)
        ]
        if valid.size < 4:
            return None
        return float(np.median(valid))

    def _backproject(self, u, v, depth, cam_info):
        fx = cam_info.k[0]
        fy = cam_info.k[4]
        cx = cam_info.k[2]
        cy = cam_info.k[5]
        if self.projection_mode == "x_forward":
            px = depth
            py = -(u - cx) * depth / fx
            pz = -(v - cy) * depth / fy
            return np.array([px, py, pz])
        px = (u - cx) * depth / fx
        py = (v - cy) * depth / fy
        pz = depth
        return np.array([px, py, pz])

    def _yolo_infer(self, image):
        if self._model is None:
            return []
        with self._model_lock:
            results = self._model(image, verbose=False)
        detections = []
        if not results or results[0].boxes is None:
            return detections
        boxes = results[0].boxes
        for i in range(len(boxes)):
            cls_id = int(boxes.cls[i].item())
            conf = float(boxes.conf[i].item())
            if conf < self.conf_threshold:
                continue
            names = results[0].names
            cls_name = names.get(cls_id, str(cls_id))
            if self.class_filter and cls_name != self.class_filter:
                continue
            xyxy = boxes.xyxy[i].cpu().numpy()
            x1, y1, x2, y2 = xyxy
            detections.append({
                "class_name": cls_name,
                "confidence": conf,
                "bbox": (int(x1), int(y1), int(x2 - x1), int(y2 - y1)),
                "center": ((x1 + x2) * 0.5, (y1 + y2) * 0.5),
            })
        return detections

    def _compute_pose(self, u, v, depth, cam_info):
        point_cam = self._backproject(u, v, depth, cam_info)
        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame,
                self.camera_frame,
                rclpy.time.Time()
            )
        except TransformException as exc:
            self.get_logger().debug(f"TF lookup failed: {exc}")
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        rot = quaternion_matrix([q.x, q.y, q.z, q.w])
        trans = np.array([t.x, t.y, t.z])
        point_map = rot @ point_cam + trans
        pose = Pose()
        pose.position.x = float(point_map[0])
        pose.position.y = float(point_map[1])
        pose.position.z = float(point_map[2])
        pose.orientation.w = 1.0
        return pose

    def _sort_anchors(self, anchors):
        anchors.sort(key=lambda a: (
            a.pose_map.position.x,
            a.pose_map.position.y,
        ))

    def _publish(self):
        if self._model is None:
            return
        with self.image_lock:
            image = self.latest_image
            depth = self.latest_depth
        if image is None or depth is None or self.camera_info is None:
            return

        raw_height, raw_width = image.shape[:2]
        depth_height, depth_width = depth.shape[:2]

        detections = self._yolo_infer(image)
        if not detections:
            return

        now = self.get_clock().now().to_msg()
        arr = SemanticAnchorArray()
        arr.header.stamp = now
        arr.header.frame_id = self.target_frame
        markers = MarkerArray()
        anchors = []
        debug_image = None
        if self.publish_debug_image:
            debug_image = image.copy()

        for det in detections:
            bbox = det["bbox"]
            x, y, w_px, h_px = bbox
            cu = x + w_px * 0.5
            cv = y + h_px * 0.5

            depth_val = self._sample_depth(depth, bbox)
            if depth_val is None:
                continue

            pose = self._compute_pose(cu, cv, depth_val, self.camera_info)
            if pose is None:
                continue

            anchor = SemanticAnchor()
            anchor.header = arr.header
            anchor.class_name = det["class_name"]
            anchor.confidence = float(det["confidence"])
            anchor.pose_map = pose
            anchor.bbox_x = int(bbox[0])
            anchor.bbox_y = int(bbox[1])
            anchor.bbox_w = int(bbox[2])
            anchor.bbox_h = int(bbox[3])
            anchor.source = "yolo_depth"
            anchors.append(anchor)

            if debug_image is not None:
                cv2.rectangle(
                    debug_image,
                    (anchor.bbox_x, anchor.bbox_y),
                    (anchor.bbox_x + anchor.bbox_w, anchor.bbox_y + anchor.bbox_h),
                    (0, 255, 255), 2,
                )
                label = f"{anchor.class_name} {anchor.confidence:.2f}"
                cv2.putText(
                    debug_image, label,
                    (anchor.bbox_x, max(20, anchor.bbox_y - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2,
                )

        if not anchors:
            return

        if self.max_anchors > 0:
            anchors = sorted(anchors, key=lambda a: float(a.confidence), reverse=True)[: self.max_anchors]
        self._sort_anchors(anchors)
        for idx, anchor in enumerate(anchors):
            anchor.anchor_id = f"tire_yolo_{idx:02d}"
            arr.anchors.append(anchor)

            marker = Marker()
            marker.header = arr.header
            marker.ns = "semantic_anchors"
            marker.id = idx
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose = anchor.pose_map
            marker.scale.x = 0.25
            marker.scale.y = 0.25
            marker.scale.z = 0.25
            marker.color.a = 0.7
            marker.color.r = 0.1
            marker.color.g = 0.9
            marker.color.b = 0.3
            markers.markers.append(marker)

            text = Marker()
            text.header = arr.header
            text.ns = "semantic_anchor_labels"
            text.id = 1000 + idx
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose = copy.deepcopy(anchor.pose_map)
            text.pose.position.z += 0.5
            text.scale.z = 0.16
            text.color.a = 1.0
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.text = f"{anchor.anchor_id}:{anchor.class_name}:{anchor.source}"
            markers.markers.append(text)

        self.anchor_pub.publish(arr)
        self.marker_pub.publish(markers)

        if debug_image is not None and self.debug_pub is not None:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_image, encoding="bgr8")
            debug_msg.header = arr.header
            self.debug_pub.publish(debug_msg)


def main():
    rclpy.init()
    node = YoloDepthAnchorNode()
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
