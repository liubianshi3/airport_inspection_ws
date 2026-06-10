import argparse
import math
import random
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


TIRE_OBJECTS = [
    {
        "name": "left_main_tire",
        "center": np.array([4.0, -8.78, 0.34], dtype=float),
        "size": np.array([0.68, 0.24, 0.68], dtype=float),
        "yaw": 0.0,
    },
    {
        "name": "right_main_tire",
        "center": np.array([4.0, -9.62, 0.34], dtype=float),
        "size": np.array([0.68, 0.24, 0.68], dtype=float),
        "yaw": 0.0,
    },
]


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


def yaw_rotation(yaw):
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.array([
        [c, -s, 0.0],
        [s, c, 0.0],
        [0.0, 0.0, 1.0],
    ])


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class TireYoloDatasetCollector(Node):
    def __init__(self, args):
        super().__init__("tire_yolo_dataset_collector")
        self.args = args
        self.bridge = CvBridge()
        self.latest_image = None
        self.camera_info = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Image, args.image_topic, self._image_cb, 10)
        self.create_subscription(CameraInfo, args.camera_info_topic, self._camera_info_cb, 10)

    def _image_cb(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"image conversion failed: {exc}")

    def _camera_info_cb(self, msg):
        self.camera_info = msg

    def wait_ready(self):
        deadline = time.monotonic() + self.args.ready_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_image is not None and self.camera_info is not None:
                try:
                    self.tf_buffer.lookup_transform(
                        self.args.camera_frame,
                        self.args.world_frame,
                        rclpy.time.Time(),
                    )
                    return True
                except TransformException:
                    pass
        return False

    def _set_robot_pose(self, x, y, yaw):
        cmd = [
            "gz",
            "model",
            "-m",
            self.args.robot_model,
            "-x",
            f"{x:.4f}",
            "-y",
            f"{y:.4f}",
            "-z",
            f"{self.args.robot_z:.4f}",
            "-Y",
            f"{yaw:.6f}",
        ]
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _object_corners(self, obj):
        half = obj["size"] * 0.5
        rot = yaw_rotation(obj["yaw"])
        corners = []
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                for sz in (-1.0, 1.0):
                    local = np.array([sx * half[0], sy * half[1], sz * half[2]])
                    corners.append(obj["center"] + rot @ local)
        return corners

    def _project_bbox(self, obj, width, height):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.args.camera_frame,
                self.args.world_frame,
                rclpy.time.Time(),
            )
        except TransformException:
            return None

        t = tf.transform.translation
        q = tf.transform.rotation
        rot = quaternion_matrix([q.x, q.y, q.z, q.w])
        trans = np.array([t.x, t.y, t.z])
        k = self.camera_info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]

        pixels = []
        for corner in self._object_corners(obj):
            p = rot @ corner + trans
            if self.args.projection_mode == "optical":
                forward = p[2]
            else:
                forward = p[0]
            if forward <= 0.05:
                continue
            if self.args.projection_mode == "optical":
                u = fx * (p[0] / forward) + cx
                v = fy * (p[1] / forward) + cy
            else:
                u = fx * (-p[1] / forward) + cx
                v = fy * (-p[2] / forward) + cy
            pixels.append((u, v))

        if not pixels:
            return None

        xs = [p[0] for p in pixels]
        ys = [p[1] for p in pixels]
        x0 = clamp(min(xs), 0, width - 1)
        y0 = clamp(min(ys), 0, height - 1)
        x1 = clamp(max(xs), 0, width - 1)
        y1 = clamp(max(ys), 0, height - 1)
        if x1 - x0 < self.args.min_box_px or y1 - y0 < self.args.min_box_px:
            return None
        return x0, y0, x1, y1

    def _sample_pose(self, rng):
        target = rng.choice(TIRE_OBJECTS)
        radius = rng.uniform(self.args.min_radius, self.args.max_radius)
        angle = rng.uniform(math.radians(self.args.min_angle_deg), math.radians(self.args.max_angle_deg))
        x = target["center"][0] - math.cos(angle) * radius
        y = target["center"][1] - math.sin(angle) * radius
        yaw = math.atan2(target["center"][1] - y, target["center"][0] - x)
        yaw += rng.uniform(-math.radians(self.args.yaw_jitter_deg), math.radians(self.args.yaw_jitter_deg))
        return x, y, yaw

    def _write_data_yaml(self, root):
        yaml_path = root / "tire_yolo.yaml"
        yaml_path.write_text(
            "\n".join([
                f"path: {root}",
                "train: images/train",
                "val: images/val",
                "names:",
                "  0: tire",
                "",
            ]),
            encoding="utf-8",
        )
        return yaml_path

    def collect(self):
        root = Path(self.args.output_dir).expanduser().resolve()
        for split in ("train", "val"):
            (root / "images" / split).mkdir(parents=True, exist_ok=True)
            (root / "labels" / split).mkdir(parents=True, exist_ok=True)
        if self.args.debug:
            (root / "debug").mkdir(parents=True, exist_ok=True)

        rng = random.Random(self.args.seed)
        captured = 0
        attempts = 0
        max_attempts = self.args.samples * self.args.max_attempts_per_sample

        while rclpy.ok() and captured < self.args.samples and attempts < max_attempts:
            attempts += 1
            x, y, yaw = self._sample_pose(rng)
            self._set_robot_pose(x, y, yaw)
            deadline = time.monotonic() + self.args.settle_s
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)

            if self.latest_image is None or self.camera_info is None:
                continue
            image = self.latest_image.copy()
            height, width = image.shape[:2]
            boxes = []
            for obj in TIRE_OBJECTS:
                bbox = self._project_bbox(obj, width, height)
                if bbox is None:
                    continue
                x0, y0, x1, y1 = bbox
                box_w = x1 - x0
                box_h = y1 - y0
                area_ratio = (box_w * box_h) / float(width * height)
                if area_ratio < self.args.min_area_ratio:
                    continue
                if area_ratio > self.args.max_area_ratio:
                    continue
                x_center = ((x0 + x1) * 0.5) / width
                y_center = ((y0 + y1) * 0.5) / height
                boxes.append((0, x_center, y_center, box_w / width, box_h / height, bbox, obj["name"]))

            if not boxes and not self.args.keep_negative:
                continue

            split = "val" if rng.random() < self.args.val_ratio else "train"
            stem = f"tire_{captured:05d}"
            image_path = root / "images" / split / f"{stem}.jpg"
            label_path = root / "labels" / split / f"{stem}.txt"
            cv2.imwrite(str(image_path), image)
            label_lines = [
                f"{cls} {xc:.6f} {yc:.6f} {bw:.6f} {bh:.6f}"
                for cls, xc, yc, bw, bh, _bbox, _name in boxes
            ]
            label_path.write_text("\n".join(label_lines) + ("\n" if label_lines else ""), encoding="utf-8")

            if self.args.debug:
                debug = image.copy()
                for _cls, _xc, _yc, _bw, _bh, bbox, name in boxes:
                    x0, y0, x1, y1 = [int(v) for v in bbox]
                    cv2.rectangle(debug, (x0, y0), (x1, y1), (0, 220, 0), 2)
                    cv2.putText(debug, name, (x0, max(18, y0 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 1)
                cv2.imwrite(str(root / "debug" / f"{stem}.jpg"), debug)

            captured += 1
            if captured % 10 == 0:
                self.get_logger().info(f"captured {captured}/{self.args.samples} tire YOLO samples")

        yaml_path = self._write_data_yaml(root)
        self._set_robot_pose(0.0, 0.0, 0.0)
        self.get_logger().info(f"dataset={root}")
        self.get_logger().info(f"data_yaml={yaml_path}")
        self.get_logger().info(f"captured={captured} attempts={attempts}")
        return captured


def parse_args():
    parser = argparse.ArgumentParser(description="Collect tire-only YOLO dataset from airport_visual_demo.world.")
    parser.add_argument("--output-dir", default="/home/dell/airport_inspection_ws/experiment_data/yolo_tire_dataset")
    parser.add_argument("--samples", type=int, default=120)
    parser.add_argument("--val-ratio", type=float, default=0.2)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--image-topic", default="/camera/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera_info")
    parser.add_argument("--camera-frame", default="3d_camera_link")
    parser.add_argument("--world-frame", default="odom")
    parser.add_argument("--projection-mode", choices=["optical", "x_forward"], default="optical")
    parser.add_argument("--robot-model", default="ugv_rover")
    parser.add_argument("--robot-z", type=float, default=0.02)
    parser.add_argument("--min-radius", type=float, default=1.3)
    parser.add_argument("--max-radius", type=float, default=4.0)
    parser.add_argument("--min-angle-deg", type=float, default=-165.0)
    parser.add_argument("--max-angle-deg", type=float, default=165.0)
    parser.add_argument("--yaw-jitter-deg", type=float, default=8.0)
    parser.add_argument("--settle-s", type=float, default=0.45)
    parser.add_argument("--ready-timeout", type=float, default=12.0)
    parser.add_argument("--min-box-px", type=float, default=8.0)
    parser.add_argument("--min-area-ratio", type=float, default=0.0008)
    parser.add_argument("--max-area-ratio", type=float, default=0.55)
    parser.add_argument("--max-attempts-per-sample", type=int, default=6)
    parser.add_argument("--keep-negative", action="store_true")
    parser.add_argument("--debug", action="store_true")
    return parser.parse_args(remove_ros_args()[1:])


def main():
    args = parse_args()
    rclpy.init()
    node = TireYoloDatasetCollector(args)
    try:
        if not node.wait_ready():
            raise RuntimeError("camera image/camera_info/tf not ready")
        captured = node.collect()
        if captured <= 0:
            raise RuntimeError("no samples captured")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
