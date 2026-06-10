import csv
import json
import math
import threading
import time
from pathlib import Path

from action_msgs.msg import GoalStatus
import cv2
import numpy as np
import rclpy
import yaml
from airport_inspection_msgs.msg import (
    EvidenceScore,
    EvidenceScoreArray,
    InspectionGoalArray,
    InspectionState,
    ReacquisitionGoal,
    SemanticAnchorArray,
)
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_from_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def normalize_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def bbox_touches_edge(bbox, width, height, margin):
    x, y, bw, bh = bbox
    if bw <= 0 or bh <= 0:
        return False
    return x <= margin or y <= margin or x + bw >= width - margin or y + bh >= height - margin


class TaskManagerNode(Node):
    def __init__(self):
        super().__init__("task_manager_node")
        for name in ("experiment_config", "inspection_items", "evidence_thresholds", "sensor_topics"):
            self.declare_parameter(name, "")
        self.declare_parameter("run_id", "run_001")
        self.declare_parameter("method", "ours")
        self.declare_parameter("world", "apron_basic.world")
        self.declare_parameter("start_delay_s", 4.0)
        self.declare_parameter("max_initial_goals", 0)
        self.declare_parameter("wait_for_search_scan_gate", False)
        self.declare_parameter("anchor_topic", "/semantic_anchors")
        self.declare_parameter("map_yaml_path", "")

        self.run_id = self.get_parameter("run_id").value
        self.method = self.get_parameter("method").value
        self.world = self.get_parameter("world").value
        self.wait_for_search_scan_gate = str(self.get_parameter("wait_for_search_scan_gate").value).lower() == "true"
        self.experiment = self._load_yaml_param("experiment_config")
        self.items_cfg = self._load_yaml_param("inspection_items")
        self.evidence_cfg = self._load_yaml_param("evidence_thresholds")
        topics = self._load_yaml_param("sensor_topics").get("topics", {})
        self.image_topic = topics.get("image", "/camera/image_raw")
        self.navigation_acceptance_radius = float(self.experiment.get("navigation_acceptance_radius_m", 0.9))
        self.navigation_yaw_acceptance_rad = float(self.experiment.get("navigation_yaw_acceptance_rad", 0.20))
        self.navigation_acceptance_requires_yaw = bool(self.experiment.get("navigation_acceptance_requires_yaw", True))
        self.navigation_acceptance_frames = [str(x) for x in self.experiment.get("navigation_acceptance_frames", ["base_link", "base_footprint"])]
        self.yolo_model_path = str(self.experiment.get(
            "yolo_model_path",
            "/home/dell/airport_inspection_ws/experiment_data/yolo_runs/tire_yolov8n/weights/best.pt",
        ))
        self.yolo_conf_threshold = float(self.experiment.get("evidence_yolo_conf_threshold", 0.25))
        self.confirm_min_area_ratio = float(self.experiment.get("target_confirm_min_area_ratio", 0.01))
        self.full_view_min_area_ratio = float(self.experiment.get("full_view_min_area_ratio", 0.03))
        self.full_view_max_area_ratio = float(self.experiment.get("full_view_max_area_ratio", 0.25))
        self.visual_align_enabled = bool(self.experiment.get("visual_align_enabled", True))
        self.visual_align_timeout_s = float(self.experiment.get("visual_align_timeout_s", 8.0))
        self.target_confirm_timeout_s = float(self.experiment.get("target_confirm_timeout_s", 5.0))
        self.final_heading_correction_enabled = bool(self.experiment.get("final_heading_correction_enabled", True))
        self.final_heading_tolerance_rad = float(self.experiment.get("final_heading_tolerance_rad", 0.10))
        self.final_heading_timeout_s = float(self.experiment.get("final_heading_timeout_s", 6.0))
        self.heading_correction_angular_speed = float(self.experiment.get("heading_correction_angular_speed", 0.28))
        self.visual_sweep_enabled = bool(self.experiment.get("visual_sweep_enabled", True))
        self.visual_sweep_offsets_deg = [
            float(v) for v in self.experiment.get("visual_sweep_offsets_deg", [0, -10, 10, -20, 20, -30, 30])
        ]
        self.visual_sweep_settle_s = float(self.experiment.get("visual_sweep_settle_s", 0.6))
        self.visual_sweep_yaw_tolerance_rad = float(self.experiment.get("visual_sweep_yaw_tolerance_rad", 0.10))
        self.allow_nav_failed_visual_fallback = bool(self.experiment.get("allow_nav_failed_visual_fallback", False))
        self.edge_margin_px = int(self.evidence_cfg.get("completeness_margin_px", 12))
        self.reacq_map_margin_m = float(self.experiment.get("reacq_map_margin_m", 0.3))
        self.reacq_footprint_radius_m = float(self.experiment.get("reacq_footprint_radius_m", 0.16))
        self._map_info = self._load_static_map(self.get_parameter("map_yaml_path").value)
        self._yolo_model = None

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_images = []
        self.anchors = {}
        self.goals = []
        self.search_scan_state = ""
        self.running = False
        self._started_once = False
        self._experiment_thread = None
        self.evidence_rows = []
        self.nav_rows = []
        self.reacq_rows = []
        self.image_rows = []
        self.pose_check_rows = []
        self.state_pub = self.create_publisher(InspectionState, "/inspection_state", 10)
        self.nav_status_pub = self.create_publisher(String, "/navigation_status", 10)
        self.current_goal_pub = self.create_publisher(String, "/current_inspection_goal", 10)
        self.score_pub = self.create_publisher(EvidenceScoreArray, "/evidence_scores", 10)
        self.reacq_pub = self.create_publisher(ReacquisitionGoal, "/reacquisition_goal", 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self._anchor_topic = self.get_parameter("anchor_topic").value
        self.create_subscription(SemanticAnchorArray, self._anchor_topic, self._anchors_cb, 10)
        goals_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(InspectionGoalArray, "/initial_inspection_goals", self._goals_cb, goals_qos)
        self.create_subscription(Image, self.image_topic, self._image_cb, 10)
        self.create_subscription(String, "/search_scan_state", self._search_scan_state_cb, 10)
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.create_timer(1.0, self._maybe_start)

        output_root = Path(self.experiment.get("output_root", "/home/dell/airport_inspection_ws/experiment_data"))
        self.run_dir = output_root / self.run_id
        for sub in ("images", "debug_images", "reports", "metrics", "rosbag", "figures"):
            (self.run_dir / sub).mkdir(parents=True, exist_ok=True)
        self.get_logger().info(f"Task manager ready: run_id={self.run_id}, method={self.method}, image={self.image_topic}")

    def _load_yaml_param(self, name):
        path = self.get_parameter(name).value
        if not path:
            return {}
        return yaml.safe_load(Path(path).read_text()) or {}

    def _load_static_map(self, map_yaml_path):
        if not map_yaml_path:
            self.get_logger().warn("No map_yaml_path provided, reacq map validation disabled")
            return None
        yaml_path = Path(str(map_yaml_path))
        if not yaml_path.exists():
            self.get_logger().warn(f"Map yaml not found, reacq map validation disabled: {yaml_path}")
            return None
        try:
            cfg = yaml.safe_load(yaml_path.read_text()) or {}
            image_path = Path(str(cfg.get("image", "")))
            if not image_path.is_absolute():
                image_path = yaml_path.parent / image_path
            image = self._read_pgm(image_path)
            resolution = float(cfg.get("resolution", 0.05))
            origin = cfg.get("origin", [0.0, 0.0, 0.0])
            negate = int(cfg.get("negate", 0))
            free_thresh = float(cfg.get("free_thresh", 0.25))
            if negate:
                occ = image.astype(np.float32) / 255.0
            else:
                occ = (255.0 - image.astype(np.float32)) / 255.0
            free = occ <= free_thresh
            self.get_logger().info(
                f"Loaded reacq validation map: {yaml_path}, size={image.shape[1]}x{image.shape[0]}, "
                f"resolution={resolution}, margin={self.reacq_map_margin_m}m"
            )
            return {
                "free": free,
                "resolution": resolution,
                "origin_x": float(origin[0]),
                "origin_y": float(origin[1]),
                "width": int(image.shape[1]),
                "height": int(image.shape[0]),
            }
        except Exception as exc:
            self.get_logger().warn(f"Failed to load map for reacq validation: {exc}")
            return None

    def _read_pgm(self, path):
        with Path(path).open("rb") as f:
            magic = f.readline().strip()
            if magic != b"P5":
                raise RuntimeError(f"Unsupported PGM format in {path}: {magic!r}")
            tokens = []
            while len(tokens) < 3:
                line = f.readline()
                if not line:
                    raise RuntimeError(f"Unexpected EOF in PGM header: {path}")
                line = line.split(b"#", 1)[0]
                tokens.extend(line.split())
            width, height, maxval = [int(x) for x in tokens[:3]]
            if maxval > 255:
                raise RuntimeError(f"Unsupported PGM maxval {maxval} in {path}")
            data = np.frombuffer(f.read(width * height), dtype=np.uint8)
            if data.size != width * height:
                raise RuntimeError(f"PGM data size mismatch in {path}")
            return data.reshape((height, width))

    def _anchors_cb(self, msg):
        self.anchors = {a.anchor_id: a for a in msg.anchors}

    def _goals_cb(self, msg):
        if self.goals:
            return
        goals = list(msg.goals)
        max_goals = int(self.get_parameter("max_initial_goals").value)
        if max_goals > 0:
            goals = goals[:max_goals]
        self.goals = goals
        self.get_logger().info(f"Received {len(self.goals)} inspection goals")

    def _image_cb(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"Image conversion failed: {exc}")
            return
        self.latest_images.append((msg.header.stamp, image))
        self.latest_images = self.latest_images[-8:]

    def _search_scan_state_cb(self, msg):
        self.search_scan_state = msg.data.strip()

    def _maybe_start(self):
        if self.running:
            return
        if self.wait_for_search_scan_gate and self.search_scan_state != "FOUND_ANCHOR":
            self._publish_state("WAIT_SEARCH_SCAN", "waiting for /search_scan_state == FOUND_ANCHOR")
            return
        if not self.goals or not self.anchors or not self.latest_images:
            self._publish_state("WAIT_SIM_READY", "waiting for anchors, goals, and camera image")
            return
        self.running = True
        self._started_once = True
        self._experiment_thread = threading.Thread(target=self._run_experiment, daemon=True)
        self._experiment_thread.start()

    def _run_once(self):
        if getattr(self, "_started_once", False):
            return
        self._started_once = True
        self._run_experiment()

    def _publish_state(self, state, message="", current_goal_id="", finished=False):
        msg = InspectionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.state = state
        msg.run_id = self.run_id
        msg.current_goal_id = current_goal_id
        msg.message = message
        msg.finished = finished
        self.state_pub.publish(msg)

    def _publish_nav_status(self, text):
        msg = String()
        msg.data = text
        self.nav_status_pub.publish(msg)

    def _run_experiment(self):
        self._publish_state("WAIT_NAV2_READY", "waiting for /navigate_to_pose")
        if not self.nav_client.wait_for_server(timeout_sec=20.0):
            self._publish_state("FINISH", "Nav2 action server unavailable", finished=True)
            self._write_reports()
            return

        self._publish_state("NAVIGATE_TO_GOAL", f"{len(self.goals)} goals queued")
        low_scores = []
        start_time = time.monotonic()
        for goal in self.goals:
            required_items = self._goal_required_items(goal)
            if self._object_items_passed(goal.object_id, required_items):
                self.get_logger().info(
                    f"SKIP_GOAL_ITEMS_ALREADY_PASSED goal={goal.goal_id} object={goal.object_id}"
                )
                continue
            result = self._navigate(goal.pose, goal.goal_id, False)
            if not result:
                if not self.allow_nav_failed_visual_fallback:
                    scores = self._nav_failure_scores(goal, "navigation_failed", False)
                    self._publish_scores(scores)
                    self._write_reports()
                    low_scores.extend(scores)
                    continue
                fallback_goal = self._goal_at_current_pose(goal)
                detection = self._prepare_visual_evidence(fallback_goal)
                if detection is None:
                    scores = self._nav_failure_scores(goal, "navigation_failed", False)
                    self._publish_scores(scores)
                    self._write_reports()
                    low_scores.extend(scores)
                    continue
                self.get_logger().info(f"NAV_FAILED_VISUAL_FALLBACK goal={goal.goal_id}")
                image_path = self._capture(
                    goal.goal_id,
                    goal.object_id,
                    goal.object_class,
                    goal.viewpoint_name,
                    False,
                    goal.expected_items,
                    detection,
                )
                scores = self._score_goal(fallback_goal, image_path, False)
                self._publish_scores(scores)
                self._write_reports()
                low_scores.extend([s for s in scores if not s.passed])
                continue
            detection = self._prepare_visual_evidence(goal)
            if detection is None:
                scores = self._visual_failure_scores(goal, "target_missing", False)
                self._publish_scores(scores)
                self._write_reports()
                low_scores.extend(scores)
                continue
            image_path = self._capture(
                goal.goal_id,
                goal.object_id,
                goal.object_class,
                goal.viewpoint_name,
                False,
                goal.expected_items,
                detection,
            )
            scores = self._score_goal(goal, image_path, False)
            self._publish_scores(scores)
            self._write_reports()
            low_scores.extend([s for s in scores if not s.passed])

        reacq_count = 0
        max_total = int(self.experiment.get("max_reacquisition_total", 8))
        max_per_item = int(self.experiment.get("max_reacquisition_per_item", 2))
        if self.method in ("ours", "random_reacq"):
            for score in low_scores:
                if reacq_count >= max_total:
                    break
                if self._item_passed(score.object_id, score.item_id):
                    continue
                candidates = self._make_reacq_candidates(score, reacq_count)
                if not candidates:
                    self.get_logger().warn(
                        f"REACQ_NO_CANDIDATE object={score.object_id} item={score.item_id}"
                    )
                    continue
                attempts = 0
                for candidate in candidates:
                    if attempts >= max_per_item:
                        self.get_logger().info(
                            f"REACQ_MAX_ATTEMPTS object={score.object_id} item={score.item_id}"
                        )
                        break
                    attempts += 1
                    reacq_items = sorted({
                        s.item_id
                        for s in low_scores
                        if s.object_id == score.object_id and not self._item_passed(s.object_id, s.item_id)
                    }) or [score.item_id]

                    self.get_logger().info(
                        f"REACQ_CANDIDATE_SELECTED reacq_id={candidate.reacq_id} "
                        f"pose=({candidate.pose.pose.position.x:.2f},{candidate.pose.pose.position.y:.2f})"
                    )
                    self.reacq_pub.publish(candidate)
                    nav_ok = self._navigate(candidate.pose, candidate.reacq_id, True)
                    pseudo_goal = self._goal_from_reacq(candidate, reacq_items)
                    if not nav_ok:
                        self.get_logger().warn(f"REACQ_CANDIDATE_NAV_FAILED reacq_id={candidate.reacq_id}")
                        self._write_reports()
                        if not self.allow_nav_failed_visual_fallback:
                            scores = self._nav_failure_scores(pseudo_goal, "navigation_failed", True)
                            self._publish_scores(scores)
                            self._write_reports()
                            continue
                        pseudo_goal = self._goal_at_current_pose(pseudo_goal)
                        detection = self._prepare_visual_evidence(pseudo_goal)
                        if detection is None:
                            scores = self._nav_failure_scores(pseudo_goal, "navigation_failed", True)
                            self._publish_scores(scores)
                            self._write_reports()
                            continue
                        self.get_logger().info(f"REACQ_NAV_FAILED_VISUAL_FALLBACK goal={candidate.reacq_id}")
                        image_path = self._capture(
                            candidate.reacq_id,
                            candidate.object_id,
                            candidate.object_class,
                            "reacquisition",
                            True,
                            reacq_items,
                            detection,
                        )
                        scores = self._score_goal(pseudo_goal, image_path, True)
                        self._publish_scores(scores)
                        self._write_reports()
                        reacq_count += 1
                        break
                    detection = self._prepare_visual_evidence(pseudo_goal)
                    if detection is None:
                        self.get_logger().info(f"REACQ_CANDIDATE_VISUAL_FAILED reacq_id={candidate.reacq_id}")
                        scores = self._visual_failure_scores(pseudo_goal, "target_missing", True)
                        self._publish_scores(scores)
                        self._write_reports()
                        continue
                    self.get_logger().info(f"REACQ_CANDIDATE_SUCCESS reacq_id={candidate.reacq_id}")
                    image_path = self._capture(
                        candidate.reacq_id,
                        candidate.object_id,
                        candidate.object_class,
                        "reacquisition",
                        True,
                        reacq_items,
                        detection,
                    )
                    scores = self._score_goal(pseudo_goal, image_path, True)
                    self._publish_scores(scores)
                    self._write_reports()
                    reacq_count += 1
                    if all(self._item_passed(score.object_id, item_id) for item_id in reacq_items):
                        self.get_logger().info(f"REACQ_ALL_ITEMS_PASSED object={score.object_id}")
                    break

        self.total_time = time.monotonic() - start_time
        self._publish_state("GENERATE_REPORT", "writing reports")
        self._write_reports()
        self._publish_state("FINISH", "experiment complete", finished=True)
        self.get_logger().info(f"Experiment finished: {self.run_dir}")

    def _navigate(self, pose, goal_id, is_reacq):
        self.current_goal_pub.publish(String(data=goal_id))
        self._record_pose_check(self._goal_like_from_pose(pose, goal_id), "before_nav", is_reacq=is_reacq)
        if self._near_goal_pose(pose):
            self.get_logger().info(f"Already near navigation goal, accepting: {goal_id}")
            self._record_nav(goal_id, True, 0.0, is_reacq)
            self._publish_nav_status("NEAR_GOAL_ACCEPTED")
            self._record_pose_check(self._goal_like_from_pose(pose, goal_id), "after_nav", True, "NEAR_GOAL_ACCEPTED", is_reacq)
            return True
        self._publish_nav_status("NAVIGATING")
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        start = time.monotonic()
        future = self.nav_client.send_goal_async(goal_msg)
        if not self._wait_future(future, 10.0):
            self.get_logger().warn(f"Navigation goal response timed out: {goal_id}")
            return self._finish_navigation(goal_id, False, time.monotonic() - start, is_reacq, "GOAL_RESPONSE_TIMEOUT", pose)
        handle = future.result()
        if handle is None or not handle.accepted:
            return self._finish_navigation(goal_id, False, time.monotonic() - start, is_reacq, "REJECTED", pose)
        result_future = handle.get_result_async()
        timeout_sec = float(self.experiment.get("navigation_timeout_s", 35.0))
        wait_status = self._wait_navigation_result(result_future, handle, timeout_sec, pose, goal_id)
        if wait_status == "NEAR_GOAL_ACCEPTED":
            return self._finish_navigation(
                goal_id,
                True,
                time.monotonic() - start,
                is_reacq,
                "NEAR_GOAL_ACCEPTED",
                pose,
            )
        if wait_status == "TIMEOUT":
            self.get_logger().warn(f"Navigation result timed out, canceling: {goal_id}")
            cancel_future = handle.cancel_goal_async()
            self._wait_future(cancel_future, 5.0)
            return self._finish_navigation(goal_id, False, time.monotonic() - start, is_reacq, "TIMEOUT_CANCELED", pose)
        result = result_future.result()
        ok = result is not None and int(result.status) == GoalStatus.STATUS_SUCCEEDED
        return self._finish_navigation(goal_id, ok, time.monotonic() - start, is_reacq, "ARRIVED" if ok else "FAILED", pose)

    def _finish_navigation(self, goal_id, ok, duration, is_reacq, status, pose):
        accepted_near = False
        if not ok and self._near_goal_pose(pose):
            ok = True
            accepted_near = True
            status = "NEAR_GOAL_ACCEPTED"
            self.get_logger().info(f"Accepting near-goal pose after Nav2 {status}: {goal_id}")
        self._record_nav(goal_id, ok, duration, is_reacq)
        self._publish_nav_status(status)
        self._record_pose_check(self._goal_like_from_pose(pose, goal_id), "after_nav", ok, status, is_reacq)
        time.sleep(1.0)
        return ok

    def _near_goal_pose(self, pose):
        gx = float(pose.pose.position.x)
        gy = float(pose.pose.position.y)
        target_yaw = yaw_from_quaternion(pose.pose.orientation)
        for frame in self.navigation_acceptance_frames:
            try:
                tf = self.tf_buffer.lookup_transform("map", frame, Time(), timeout=Duration(seconds=0.2))
            except TransformException:
                continue
            dx = float(tf.transform.translation.x) - gx
            dy = float(tf.transform.translation.y) - gy
            dist = math.hypot(dx, dy)
            current_yaw = yaw_from_quaternion(tf.transform.rotation)
            yaw_error = abs(normalize_angle(current_yaw - target_yaw))
            if dist <= self.navigation_acceptance_radius and yaw_error <= self.navigation_yaw_acceptance_rad:
                return True
            if dist <= self.navigation_acceptance_radius:
                if not self.navigation_acceptance_requires_yaw:
                    self.get_logger().info(
                        f"NEAR_GOAL_POSITION_ACCEPTED frame={frame} dist={dist:.2f} "
                        f"yaw_error={math.degrees(yaw_error):.1f}deg "
                        f"limit={math.degrees(self.navigation_yaw_acceptance_rad):.1f}deg",
                        throttle_duration_sec=2.0,
                    )
                    return True
                self.get_logger().info(
                    f"NEAR_GOAL_POSITION_ONLY frame={frame} dist={dist:.2f} "
                    f"yaw_error={math.degrees(yaw_error):.1f}deg "
                    f"limit={math.degrees(self.navigation_yaw_acceptance_rad):.1f}deg",
                    throttle_duration_sec=2.0,
                )
        return False

    def _wait_navigation_result(self, result_future, handle, timeout_sec, pose, goal_id):
        deadline = time.monotonic() + float(timeout_sec)
        while rclpy.ok() and not result_future.done() and time.monotonic() < deadline:
            if self._near_goal_pose(pose):
                self.get_logger().info(f"Canceling Nav2 action after near-goal acceptance: {goal_id}")
                cancel_future = handle.cancel_goal_async()
                self._wait_future(cancel_future, 2.0)
                return "NEAR_GOAL_ACCEPTED"
            time.sleep(0.10)
        if result_future.done():
            return "DONE"
        return "TIMEOUT"

    def _wait_future(self, future, timeout_sec):
        deadline = time.monotonic() + float(timeout_sec)
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        return future.done()

    def _record_nav(self, goal_id, success, duration, is_reacq):
        self.nav_rows.append({
            "run_id": self.run_id,
            "goal_id": goal_id,
            "success": success,
            "duration_s": round(duration, 3),
            "is_reacquisition": is_reacq,
        })
        self._write_reports()

    def _goal_like_from_pose(self, pose, goal_id):
        class GoalLike:
            pass
        g = GoalLike()
        g.goal_id = goal_id
        g.object_id = self._object_id_from_goal_id(goal_id)
        g.object_class = ""
        g.pose = pose
        return g

    def _object_id_from_goal_id(self, goal_id):
        goal_id = str(goal_id)
        for object_id in self.anchors.keys():
            if goal_id == object_id or goal_id.startswith(f"{object_id}_") or f"_{object_id}_" in goal_id:
                return object_id
        for goal in self.goals:
            if getattr(goal, "goal_id", "") == goal_id:
                return getattr(goal, "object_id", "")
        return ""

    def _current_pose_map(self):
        for frame in self.navigation_acceptance_frames:
            try:
                tf = self.tf_buffer.lookup_transform("map", frame, Time(), timeout=Duration(seconds=0.2))
            except TransformException:
                continue
            return {
                "frame": frame,
                "x": float(tf.transform.translation.x),
                "y": float(tf.transform.translation.y),
                "yaw": yaw_from_quaternion(tf.transform.rotation),
            }
        return None

    def _round_or_blank(self, value, digits=3):
        if value is None:
            return ""
        if isinstance(value, float) and not math.isfinite(value):
            return ""
        return round(float(value), digits)

    def _record_pose_check(self, goal, phase, nav_success=None, nav_status="", is_reacq=False):
        current = self._current_pose_map()
        goal_pose = getattr(goal, "pose", None)
        goal_id = str(getattr(goal, "goal_id", ""))
        object_id = str(getattr(goal, "object_id", "")) or self._object_id_from_goal_id(goal_id)
        object_class = str(getattr(goal, "object_class", ""))
        anchor = self.anchors.get(object_id)

        gx = float(goal_pose.pose.position.x) if goal_pose is not None else None
        gy = float(goal_pose.pose.position.y) if goal_pose is not None else None
        gyaw = yaw_from_quaternion(goal_pose.pose.orientation) if goal_pose is not None else None

        ax = float(anchor.pose_map.position.x) if anchor is not None else None
        ay = float(anchor.pose_map.position.y) if anchor is not None else None
        ayaw = yaw_from_quaternion(anchor.pose_map.orientation) if anchor is not None else None

        position_error = None
        yaw_error = None
        bearing_error = None
        distance_to_anchor = None
        goal_distance_to_anchor = None
        diagnosis = "TF_UNAVAILABLE"

        if current is not None and gx is not None and gy is not None and gyaw is not None:
            position_error = math.hypot(current["x"] - gx, current["y"] - gy)
            yaw_error = abs(normalize_angle(current["yaw"] - gyaw))
            diagnosis = "POSE_OK"
            if ax is not None and ay is not None:
                distance_to_anchor = math.hypot(current["x"] - ax, current["y"] - ay)
                goal_distance_to_anchor = math.hypot(gx - ax, gy - ay)
                bearing_to_anchor = math.atan2(ay - current["y"], ax - current["x"])
                bearing_error = abs(normalize_angle(current["yaw"] - bearing_to_anchor))

            scoring = self.experiment.get("observation_scoring", {})
            min_anchor_distance = float(scoring.get("min_distance_m", 0.0))
            max_anchor_distance = float(scoring.get("max_distance_m", float("inf")))
            bearing_limit = max(self.navigation_yaw_acceptance_rad, math.radians(20.0))

            if position_error > self.navigation_acceptance_radius:
                diagnosis = "NAV_POSITION_ERROR"
            elif yaw_error > self.navigation_yaw_acceptance_rad:
                diagnosis = "NAV_GOAL_YAW_ERROR"
            elif bearing_error is not None and bearing_error > bearing_limit:
                diagnosis = "NOT_FACING_ANCHOR"
            elif distance_to_anchor is not None and distance_to_anchor < min_anchor_distance:
                diagnosis = "TOO_CLOSE_TO_ANCHOR"
            elif distance_to_anchor is not None and distance_to_anchor > max_anchor_distance:
                diagnosis = "TOO_FAR_FROM_ANCHOR"

        row = {
            "run_id": self.run_id,
            "timestamp": round(time.time(), 3),
            "phase": phase,
            "goal_id": goal_id,
            "object_id": object_id,
            "object_class": object_class,
            "is_reacquisition": bool(is_reacq),
            "nav_success": "" if nav_success is None else bool(nav_success),
            "nav_status": nav_status,
            "frame": current["frame"] if current is not None else "",
            "goal_x": self._round_or_blank(gx),
            "goal_y": self._round_or_blank(gy),
            "goal_yaw_deg": self._round_or_blank(math.degrees(gyaw) if gyaw is not None else None, 2),
            "current_x": self._round_or_blank(current["x"] if current is not None else None),
            "current_y": self._round_or_blank(current["y"] if current is not None else None),
            "current_yaw_deg": self._round_or_blank(math.degrees(current["yaw"]) if current is not None else None, 2),
            "anchor_x": self._round_or_blank(ax),
            "anchor_y": self._round_or_blank(ay),
            "anchor_yaw_deg": self._round_or_blank(math.degrees(ayaw) if ayaw is not None else None, 2),
            "position_error_m": self._round_or_blank(position_error),
            "yaw_error_deg": self._round_or_blank(math.degrees(yaw_error) if yaw_error is not None else None, 2),
            "bearing_error_to_anchor_deg": self._round_or_blank(
                math.degrees(bearing_error) if bearing_error is not None else None,
                2,
            ),
            "distance_to_anchor_m": self._round_or_blank(distance_to_anchor),
            "goal_distance_to_anchor_m": self._round_or_blank(goal_distance_to_anchor),
            "diagnosis": diagnosis,
        }
        self.pose_check_rows.append(row)
        self.get_logger().info(
            f"POSE_CHECK phase={phase} goal={goal_id} object={object_id or '-'} "
            f"status={nav_status or '-'} diagnosis={diagnosis} "
            f"goal=({row['goal_x']},{row['goal_y']},{row['goal_yaw_deg']}deg) "
            f"current=({row['current_x']},{row['current_y']},{row['current_yaw_deg']}deg) "
            f"anchor=({row['anchor_x']},{row['anchor_y']}) "
            f"pos_err={row['position_error_m']}m yaw_err={row['yaw_error_deg']}deg "
            f"bearing_err={row['bearing_error_to_anchor_deg']}deg dist_anchor={row['distance_to_anchor_m']}m"
        )
        self._write_reports()
        return row

    def _prepare_visual_evidence(self, goal):
        if goal.object_class != "tire":
            return self._latest_detection()
        self._record_pose_check(goal, "before_visual")
        self.get_logger().info(f"VISUAL_ALIGN_START goal={goal.goal_id}")
        detection = None
        if self.final_heading_correction_enabled:
            self._correct_heading_to_goal(goal)
        if self.visual_sweep_enabled:
            detection = self._visual_sweep_confirm(goal)
        if detection is None and self.visual_align_enabled:
            detection = self._visual_align_to_target(goal, self.visual_align_timeout_s)
        if detection is None:
            detection = self._confirm_target_visible(goal, self.target_confirm_timeout_s)
        if detection is None:
            self.get_logger().warn(f"VISUAL_ALIGN_FAILED goal={goal.goal_id}")
            self._stop_robot()
            return None
        self.get_logger().info(
            f"VISUAL_ALIGN_SUCCESS goal={goal.goal_id} "
            f"conf={detection['confidence']:.3f} area={detection['area_ratio']:.4f} "
            f"center_error={detection['center_error']:.3f}"
        )
        self._stop_robot()
        return detection

    def _goal_yaw(self, goal):
        return yaw_from_quaternion(goal.pose.pose.orientation)

    def _current_yaw(self, frame="base_link"):
        try:
            tf = self.tf_buffer.lookup_transform("map", frame, Time(), timeout=Duration(seconds=0.2))
        except TransformException:
            return None
        return yaw_from_quaternion(tf.transform.rotation)

    def _rotate_to_yaw(self, target_yaw, timeout_s, tolerance_rad=None):
        tolerance = self.final_heading_tolerance_rad if tolerance_rad is None else float(tolerance_rad)
        deadline = time.monotonic() + float(timeout_s)
        last_error = None
        while time.monotonic() < deadline:
            current_yaw = self._current_yaw()
            if current_yaw is None:
                time.sleep(0.05)
                continue
            error = normalize_angle(target_yaw - current_yaw)
            last_error = error
            if abs(error) <= tolerance:
                self._stop_robot()
                return True, abs(error)
            angular = clamp(1.2 * error, -self.heading_correction_angular_speed, self.heading_correction_angular_speed)
            self._publish_cmd(angular=angular, linear=0.0)
            time.sleep(0.08)
        self._stop_robot()
        return False, abs(last_error) if last_error is not None else float("inf")

    def _correct_heading_to_goal(self, goal):
        target_yaw = self._goal_yaw(goal)
        ok, err = self._rotate_to_yaw(
            target_yaw,
            self.final_heading_timeout_s,
            self.final_heading_tolerance_rad,
        )
        self.get_logger().info(
            f"FINAL_HEADING_CORRECTION goal={goal.goal_id} ok={ok} "
            f"yaw_error={math.degrees(err):.1f}deg"
        )
        return ok

    def _visual_sweep_confirm(self, goal):
        target_yaw = self._goal_yaw(goal)
        best = None
        for offset_deg in self.visual_sweep_offsets_deg:
            sweep_yaw = normalize_angle(target_yaw + math.radians(offset_deg))
            ok, err = self._rotate_to_yaw(
                sweep_yaw,
                self.final_heading_timeout_s,
                self.visual_sweep_yaw_tolerance_rad,
            )
            self.get_logger().info(
                f"VISUAL_SWEEP_POSE goal={goal.goal_id} offset={offset_deg:.0f}deg "
                f"ok={ok} yaw_error={math.degrees(err):.1f}deg"
            )
            time.sleep(self.visual_sweep_settle_s)
            detection = self._confirm_target_visible(goal, 0.6)
            if detection is None:
                continue
            if best is None or (detection["confidence"], detection["area_ratio"]) > (best["confidence"], best["area_ratio"]):
                best = detection
            if (
                detection["confidence"] >= self.yolo_conf_threshold
                and detection["area_ratio"] >= self.confirm_min_area_ratio
                and detection["area_ratio"] <= self.full_view_max_area_ratio
                and not detection["touches_edge"]
            ):
                self.get_logger().info(
                    f"VISUAL_SWEEP_HIT goal={goal.goal_id} offset={offset_deg:.0f}deg "
                    f"conf={detection['confidence']:.3f} area={detection['area_ratio']:.4f}"
                )
                return detection
        self._rotate_to_yaw(target_yaw, self.final_heading_timeout_s, self.visual_sweep_yaw_tolerance_rad)
        return best

    def _get_yolo_model(self):
        if self._yolo_model is not None:
            return self._yolo_model
        from ultralytics import YOLO

        self._yolo_model = YOLO(str(Path(self.yolo_model_path).expanduser()))
        self.get_logger().info(f"Evidence YOLO model loaded: {self.yolo_model_path}")
        return self._yolo_model

    def _detect_tire_in_image(self, image):
        if image is None:
            return None
        model = self._get_yolo_model()
        results = model.predict(image, conf=self.yolo_conf_threshold, verbose=False)
        if not results:
            return None
        result = results[0]
        boxes = getattr(result, "boxes", None)
        if boxes is None:
            return None
        names = getattr(result, "names", {}) or {}
        h, w = image.shape[:2]
        best = None
        for box in boxes:
            cls_id = int(box.cls[0])
            if str(names.get(cls_id, cls_id)) != "tire":
                continue
            x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].cpu().numpy().tolist()]
            bw = max(0.0, x2 - x1)
            bh = max(0.0, y2 - y1)
            area_ratio = (bw * bh) / float(max(1, w * h))
            det = {
                "confidence": float(box.conf[0]),
                "bbox": (int(round(x1)), int(round(y1)), int(round(bw)), int(round(bh))),
                "area_ratio": float(area_ratio),
                "center_error": float(((x1 + bw * 0.5) - (w * 0.5)) / float(max(1, w))),
                "touches_edge": bbox_touches_edge(
                    (int(round(x1)), int(round(y1)), int(round(bw)), int(round(bh))),
                    w,
                    h,
                    self.edge_margin_px,
                ),
                "image_width": int(w),
                "image_height": int(h),
                "image": image.copy(),
            }
            if best is None or (det["confidence"], det["area_ratio"]) > (best["confidence"], best["area_ratio"]):
                best = det
        return best

    def _latest_detection(self):
        if not self.latest_images:
            return None
        return self._detect_tire_in_image(self.latest_images[-1][1])

    def _confirm_target_visible(self, goal, timeout_s=5.0):
        deadline = time.monotonic() + float(timeout_s)
        best = None
        while time.monotonic() < deadline:
            time.sleep(0.15)
            detection = self._latest_detection()
            if detection is None:
                continue
            if best is None or (detection["confidence"], detection["area_ratio"]) > (best["confidence"], best["area_ratio"]):
                best = detection
            if (
                detection["confidence"] >= self.yolo_conf_threshold
                and detection["area_ratio"] >= self.confirm_min_area_ratio
                and detection["area_ratio"] <= self.full_view_max_area_ratio
                and not detection["touches_edge"]
            ):
                return detection
        return (
            best
            if best is not None
            and best["area_ratio"] >= self.confirm_min_area_ratio
            and best["area_ratio"] <= self.full_view_max_area_ratio
            and not best["touches_edge"]
            else None
        )

    def _visual_align_to_target(self, goal, max_time_s=8.0):
        start = time.monotonic()
        last_scan = None
        while time.monotonic() - start < float(max_time_s):
            elapsed = time.monotonic() - start
            detection = self._latest_detection()
            if detection is None:
                if elapsed < 2.0:
                    angular = 0.18
                elif elapsed < 4.0:
                    angular = -0.18
                else:
                    angular = 0.0
                self._publish_cmd(angular=angular, linear=0.0)
                time.sleep(0.2)
                continue

            err = float(detection["center_error"])
            area = float(detection["area_ratio"])
            self.get_logger().info(
                f"VISUAL_ALIGN bbox_center_error={err:.3f} bbox_area_ratio={area:.4f}",
                throttle_duration_sec=1.0,
            )
            if area > self.full_view_max_area_ratio:
                self.get_logger().warn(
                    f"VISUAL_ALIGN_REJECT_TOO_LARGE goal={goal.goal_id} area={area:.4f}"
                )
                self._stop_robot()
                return None
            if abs(err) > 0.08:
                self._publish_cmd(angular=clamp(-0.30 * err, -0.18, 0.18), linear=0.0)
                time.sleep(0.2)
                continue
            if detection["touches_edge"]:
                ang = clamp(-0.15 * err, -0.12, 0.12) if abs(err) > 0.02 else 0.08
                self._publish_cmd(angular=ang, linear=0.0)
                time.sleep(0.2)
                continue
            self._stop_robot()
            return detection
        self._stop_robot()
        return self._confirm_target_visible(goal, 1.0)

    def _publish_cmd(self, angular, linear):
        msg = Twist()
        msg.angular.z = float(angular)
        msg.linear.x = float(linear)
        self.cmd_pub.publish(msg)

    def _stop_robot(self):
        self.cmd_pub.publish(Twist())

    def _capture(self, goal_id, object_id, object_class, viewpoint_name, is_reacq, expected_items=None, confirmed_detection=None):
        frames = []
        detections = []
        if confirmed_detection is not None and confirmed_detection.get("image") is not None:
            frames.append(confirmed_detection["image"].copy())
            detections.append(confirmed_detection)
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline and len(frames) < 3:
            time.sleep(0.15)
            if self.latest_images:
                frame = self.latest_images[-1][1].copy()
                frames.append(frame)
                detections.append(self._detect_tire_in_image(frame))
        if not frames and self.latest_images:
            frame = self.latest_images[-1][1].copy()
            frames = [frame]
            detections = [self._detect_tire_in_image(frame)]
        if not frames:
            frames = [np.zeros((480, 640, 3), dtype=np.uint8)]
            detections = [None]

        def frame_quality(idx):
            det = detections[idx] if idx < len(detections) else None
            if det is None:
                return (0.0, 0.0, 0.0, 0.0, self._sharpness(frames[idx]))
            area = float(det["area_ratio"])
            full_view_score = 1.0 if self.full_view_min_area_ratio <= area <= self.full_view_max_area_ratio and not det["touches_edge"] else 0.0
            edge_score = 0.0 if det["touches_edge"] else 1.0
            center_score = 1.0 - min(abs(float(det["center_error"])) / 0.5, 1.0)
            return (full_view_score, edge_score, center_score, float(det["confidence"]), area)

        best_idx = max(range(len(frames)), key=frame_quality)
        best_detection = detections[best_idx] if best_idx < len(detections) else None
        stem = f"{goal_id}_{'reacq' if is_reacq else 'initial'}"
        chosen_path = self.run_dir / "images" / f"{stem}_best.jpg"
        for idx, frame in enumerate(frames):
            cv2.imwrite(str(self.run_dir / "images" / f"{stem}_{idx}.jpg"), frame)
        cv2.imwrite(str(chosen_path), frames[best_idx])
        self.image_rows.append({
            "run_id": self.run_id,
            "timestamp": time.time(),
            "goal_id": goal_id,
            "object_id": object_id,
            "object_class": object_class,
            "viewpoint_name": viewpoint_name,
            "image_path": str(chosen_path),
            "expected_items": ";".join(str(item) for item in (expected_items or [])),
            "is_reacquisition": is_reacq,
            "target_confirmed": best_detection is not None,
            "confirm_confidence": round(float(best_detection["confidence"]), 4) if best_detection else 0.0,
            "confirm_bbox_area": round(float(best_detection["area_ratio"]), 5) if best_detection else 0.0,
            "confirm_bbox_x": int(best_detection["bbox"][0]) if best_detection else "",
            "confirm_bbox_y": int(best_detection["bbox"][1]) if best_detection else "",
            "confirm_bbox_w": int(best_detection["bbox"][2]) if best_detection else "",
            "confirm_bbox_h": int(best_detection["bbox"][3]) if best_detection else "",
            "confirm_center_error": round(float(best_detection["center_error"]), 4) if best_detection else "",
            "confirm_touches_edge": bool(best_detection["touches_edge"]) if best_detection else False,
            "confirm_full_view_ok": bool(
                best_detection
                and self.full_view_min_area_ratio <= float(best_detection["area_ratio"]) <= self.full_view_max_area_ratio
                and not best_detection["touches_edge"]
            ),
        })
        return str(chosen_path)

    def _score_goal(self, goal, image_path, is_reacq):
        anchor = self.anchors.get(goal.object_id)
        image = cv2.imread(image_path)
        if image is None:
            image = np.zeros((480, 640, 3), dtype=np.uint8)
        h, w = image.shape[:2]
        detection = self._detect_tire_in_image(image) if goal.object_class == "tire" else None
        items = goal.expected_items or self.items_cfg.get("objects", {}).get(goal.object_class, {}).get("required_items", [])
        threshold = float(self.items_cfg.get("objects", {}).get(goal.object_class, {}).get("threshold", 0.75))
        scores = []
        for item_id in items:
            visibility = float(detection["confidence"]) if detection else 0.0
            bbox = detection["bbox"] if detection else (0, 0, 0, 0)
            scale_score, scale_reason = self._scale_score(goal.object_class, bbox, w, h)
            completeness = self._completeness(bbox, w, h)
            sharpness = clamp(self._sharpness(image) / float(self.evidence_cfg.get("sharpness_ref", 100.0)), 0.0, 1.0)
            exposure = self._exposure_score(image)
            angle = self._angle_score(goal, anchor)
            if detection is None:
                sharpness = 0.0
                exposure = 0.0
                angle = 0.0
            weights = self.evidence_cfg.get("quality_weights", {})
            q_total = (
                float(weights.get("visibility", 0.25)) * visibility
                + float(weights.get("scale_score", 0.20)) * scale_score
                + float(weights.get("completeness", 0.20)) * completeness
                + float(weights.get("sharpness_score", 0.15)) * sharpness
                + float(weights.get("exposure_score", 0.10)) * exposure
                + float(weights.get("angle_score", 0.10)) * angle
            )
            failure_reason = self._failure_reason(visibility, scale_score, completeness, sharpness, exposure, angle, scale_reason)
            if detection is None:
                failure_reason = "target_missing"
            score = EvidenceScore()
            score.header.stamp = self.get_clock().now().to_msg()
            score.header.frame_id = "map"
            score.score_id = f"{goal.goal_id}_{item_id}_{'reacq' if is_reacq else 'initial'}"
            score.run_id = self.run_id
            score.goal_id = goal.goal_id
            score.object_id = goal.object_id
            score.object_class = goal.object_class
            score.item_id = item_id
            score.image_path = image_path
            score.q_total = float(q_total)
            score.visibility = float(visibility)
            score.scale_score = float(scale_score)
            score.completeness = float(completeness)
            score.sharpness_score = float(sharpness)
            score.exposure_score = float(exposure)
            score.angle_score = float(angle)
            score.passed = bool(q_total >= threshold)
            score.failure_reason = "" if score.passed else failure_reason
            score.is_reacquisition = is_reacq
            scores.append(score)
            self.evidence_rows.append(self._score_row(score))
        return scores

    def _visual_failure_scores(self, goal, reason, is_reacq=False):
        items = goal.expected_items or self.items_cfg.get("objects", {}).get(goal.object_class, {}).get("required_items", [])
        scores = []
        for item_id in items:
            score = EvidenceScore()
            score.header.stamp = self.get_clock().now().to_msg()
            score.header.frame_id = "map"
            score.score_id = f"{goal.goal_id}_{item_id}_{reason}"
            score.run_id = self.run_id
            score.goal_id = goal.goal_id
            score.object_id = goal.object_id
            score.object_class = goal.object_class
            score.item_id = item_id
            score.image_path = ""
            score.q_total = 0.0
            score.visibility = 0.0
            score.scale_score = 0.0
            score.completeness = 0.0
            score.sharpness_score = 0.0
            score.exposure_score = 0.0
            score.angle_score = 0.0
            score.passed = False
            score.failure_reason = reason
            score.is_reacquisition = bool(is_reacq)
            scores.append(score)
            self.evidence_rows.append(self._score_row(score))
        return scores

    def _nav_failure_scores(self, goal, reason, is_reacq=False):
        items = goal.expected_items or self.items_cfg.get("objects", {}).get(goal.object_class, {}).get("required_items", [])
        scores = []
        for item_id in items:
            score = EvidenceScore()
            score.header.stamp = self.get_clock().now().to_msg()
            score.header.frame_id = "map"
            score.score_id = f"{goal.goal_id}_{item_id}_{reason}"
            score.run_id = self.run_id
            score.goal_id = goal.goal_id
            score.object_id = goal.object_id
            score.object_class = goal.object_class
            score.item_id = item_id
            score.image_path = ""
            score.q_total = 0.0
            score.visibility = 0.0
            score.scale_score = 0.0
            score.completeness = 0.0
            score.sharpness_score = 0.0
            score.exposure_score = 0.0
            score.angle_score = 0.0
            score.passed = False
            score.failure_reason = reason
            score.is_reacquisition = bool(is_reacq)
            scores.append(score)
            self.evidence_rows.append(self._score_row(score))
        return scores

    def _anchor_bbox(self, anchor, width, height):
        if anchor is None:
            return (0, 0, 0, 0)
        x = clamp(int(anchor.bbox_x), 0, width - 1)
        y = clamp(int(anchor.bbox_y), 0, height - 1)
        bw = clamp(int(anchor.bbox_w), 0, width - x)
        bh = clamp(int(anchor.bbox_h), 0, height - y)
        return x, y, bw, bh

    def _scale_score(self, object_class, bbox, width, height):
        _, _, bw, bh = bbox
        ratio = (bw * bh) / float(max(1, width * height))
        lo, hi = self.evidence_cfg.get("scale_ranges", {}).get(object_class, [0.03, 0.5])
        if ratio <= 0.0:
            return 0.0, "target_missing"
        if ratio < lo:
            return clamp(ratio / lo, 0.0, 1.0), "target_too_small"
        if ratio > hi:
            return clamp(hi / ratio, 0.0, 1.0), "target_too_large"
        center = (lo + hi) * 0.5
        span = max(hi - lo, 1e-6)
        return clamp(1.0 - abs(ratio - center) / span, 0.75, 1.0), ""

    def _completeness(self, bbox, width, height):
        x, y, bw, bh = bbox
        if bw <= 0 or bh <= 0:
            return 0.0
        margin = int(self.evidence_cfg.get("completeness_margin_px", 12))
        touches = x <= margin or y <= margin or x + bw >= width - margin or y + bh >= height - margin
        return 0.45 if touches else 1.0

    def _sharpness(self, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        return float(cv2.Laplacian(gray, cv2.CV_64F).var())

    def _exposure_score(self, image):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        mean = float(np.mean(gray))
        over = float(np.mean(gray > 245))
        under = float(np.mean(gray < 10))
        mean_score = 1.0 - min(abs(mean - 128.0) / 128.0, 1.0)
        return clamp(mean_score * (1.0 - over) * (1.0 - under), 0.0, 1.0)

    def _angle_score(self, goal, anchor):
        if anchor is None:
            return 0.0
        gx = goal.pose.pose.position.x
        gy = goal.pose.pose.position.y
        ox = anchor.pose_map.position.x
        oy = anchor.pose_map.position.y
        desired = math.atan2(oy - gy, ox - gx)
        actual = yaw_from_quaternion(goal.pose.pose.orientation)
        err = abs((desired - actual + math.pi) % (2.0 * math.pi) - math.pi)
        if err < math.radians(15.0):
            return 1.0
        if err > math.radians(45.0):
            return 0.2
        return 1.0 - (err - math.radians(15.0)) / math.radians(30.0) * 0.6

    def _failure_reason(self, visibility, scale, completeness, sharpness, exposure, angle, scale_reason):
        checks = [
            (visibility, "visibility_low"),
            (scale, scale_reason or "scale_low"),
            (completeness, "completeness_low"),
            (sharpness, "sharpness_low"),
            (exposure, "exposure_low"),
            (angle, "angle_low"),
        ]
        return min(checks, key=lambda x: x[0])[1]

    def _reacq_base_view(self, reason, idx):
        if reason in ("target_missing", "visibility_low"):
            return 0.0, 2.0
        if reason == "completeness_low":
            return math.radians(25.0 if idx % 2 == 0 else -25.0), 2.0
        if reason == "target_too_small":
            return math.radians(12.0 if idx % 2 == 0 else -12.0), 1.4
        if reason == "target_too_large":
            return math.radians(20.0 if idx % 2 == 0 else -20.0), 2.2
        return math.radians(20.0 if idx % 2 == 0 else -20.0), 2.0

    def _reacq_candidate_specs(self, base_angle, base_distance):
        angle_offsets = [
            0.0,
            math.radians(20.0),
            math.radians(-20.0),
            math.radians(35.0),
            math.radians(-35.0),
        ]
        distances = [
            clamp(base_distance, 1.2, 2.5),
            clamp(base_distance + 0.4, 1.2, 2.5),
            clamp(base_distance - 0.3, 1.2, 2.5),
        ]
        seen = set()
        for distance in distances:
            for offset in angle_offsets:
                angle = base_angle + offset
                key = (round(angle, 4), round(distance, 3))
                if key in seen:
                    continue
                seen.add(key)
                yield angle, distance

    def _world_to_map_cell(self, x, y):
        if self._map_info is None:
            return None
        resolution = self._map_info["resolution"]
        mx = int(math.floor((x - self._map_info["origin_x"]) / resolution))
        my = int(math.floor((y - self._map_info["origin_y"]) / resolution))
        return mx, my

    def _point_inside_map(self, x, y, margin=0.0):
        if self._map_info is None:
            return True
        min_x = self._map_info["origin_x"] + margin
        min_y = self._map_info["origin_y"] + margin
        max_x = self._map_info["origin_x"] + self._map_info["width"] * self._map_info["resolution"] - margin
        max_y = self._map_info["origin_y"] + self._map_info["height"] * self._map_info["resolution"] - margin
        return min_x <= x <= max_x and min_y <= y <= max_y

    def _map_cell_free(self, x, y):
        if self._map_info is None:
            return True
        cell = self._world_to_map_cell(x, y)
        if cell is None:
            return True
        mx, my = cell
        if mx < 0 or my < 0 or mx >= self._map_info["width"] or my >= self._map_info["height"]:
            return False
        row = self._map_info["height"] - 1 - my
        return bool(self._map_info["free"][row, mx])

    def _reacq_pose_valid(self, x, y):
        if not self._point_inside_map(x, y, self.reacq_map_margin_m):
            return False, "OUT_OF_MAP_MARGIN"
        samples = [(0.0, 0.0)]
        radius = max(0.0, self.reacq_footprint_radius_m)
        if radius > 0.0:
            samples.extend([
                (radius, 0.0),
                (-radius, 0.0),
                (0.0, radius),
                (0.0, -radius),
                (radius * 0.7071, radius * 0.7071),
                (radius * 0.7071, -radius * 0.7071),
                (-radius * 0.7071, radius * 0.7071),
                (-radius * 0.7071, -radius * 0.7071),
            ])
        for dx, dy in samples:
            sx = x + dx
            sy = y + dy
            if not self._point_inside_map(sx, sy, 0.0):
                return False, "FOOTPRINT_OUT_OF_MAP"
            if not self._map_cell_free(sx, sy):
                return False, "OCCUPIED_MAP_CELL"
        return True, ""

    def _current_pose_inside_reacq_map(self):
        if self._map_info is None:
            return True
        for frame in self.navigation_acceptance_frames:
            try:
                tf = self.tf_buffer.lookup_transform("map", frame, Time(), timeout=Duration(seconds=0.2))
            except TransformException:
                continue
            x = float(tf.transform.translation.x)
            y = float(tf.transform.translation.y)
            valid, _ = self._reacq_pose_valid(x, y)
            return valid
        return True

    def _make_reacq_candidates(self, score, idx):
        anchor = self.anchors.get(score.object_id)
        if anchor is None:
            return []
        reason = score.failure_reason or ""
        if not self._current_pose_inside_reacq_map():
            self.get_logger().warn("NO_VALID_REACQ_CANDIDATE: current robot pose is outside validated map")
            return []
        ox = anchor.pose_map.position.x
        oy = anchor.pose_map.position.y
        base_angle, base_distance = self._reacq_base_view(reason, idx)
        candidates = []
        rejected = []
        for angle, distance in self._reacq_candidate_specs(base_angle, base_distance):
            gx = ox - math.cos(angle) * distance
            gy = oy - math.sin(angle) * distance
            valid, reject_reason = self._reacq_pose_valid(gx, gy)
            if not valid:
                rejected.append((round(gx, 3), round(gy, 3), reject_reason))
                continue
            yaw = math.atan2(oy - gy, ox - gx)
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = gx
            pose.pose.position.y = gy
            q = quaternion_from_yaw(yaw)
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
            goal = ReacquisitionGoal()
            goal.header = pose.header
            goal.reacq_id = f"reacq_{idx}_{score.object_id}_{score.item_id}_{len(candidates)}"
            goal.object_id = score.object_id
            goal.object_class = score.object_class
            goal.item_id = score.item_id
            goal.failure_reason = score.failure_reason
            goal.pose = pose
            goal.expected_gain = 0.25
            goal.motion_cost = distance
            goal.priority = len(candidates)
            self.reacq_rows.append({
                "run_id": self.run_id,
                "reacq_id": goal.reacq_id,
                "object_id": goal.object_id,
                "item_id": goal.item_id,
                "failure_reason": goal.failure_reason,
                "x": gx,
                "y": gy,
                "anchor_x": ox,
                "anchor_y": oy,
                "distance_to_anchor": round(math.hypot(gx - ox, gy - oy), 3),
            })
            candidates.append(goal)
        if not candidates:
            self.get_logger().warn(
                f"REACQ_CANDIDATE_GENERATED object={score.object_id} item={score.item_id} "
                f"reason={reason} all_rejected={rejected[:5]}"
            )
        else:
            self.get_logger().info(
                f"REACQ_CANDIDATE_GENERATED object={score.object_id} item={score.item_id} "
                f"reason={reason} valid={len(candidates)} rejected={len(rejected)}"
            )
        return candidates

    def _goal_from_reacq(self, reacq, expected_items):
        class GoalLike:
            pass
        g = GoalLike()
        g.goal_id = reacq.reacq_id
        g.object_id = reacq.object_id
        g.object_class = reacq.object_class
        g.viewpoint_name = "reacquisition"
        g.pose = reacq.pose
        g.expected_items = expected_items
        return g

    def _goal_at_current_pose(self, goal):
        class GoalLike:
            pass
        g = GoalLike()
        g.goal_id = goal.goal_id
        g.object_id = goal.object_id
        g.object_class = goal.object_class
        g.viewpoint_name = getattr(goal, "viewpoint_name", "visual_fallback")
        g.expected_items = list(getattr(goal, "expected_items", []) or [])
        g.pose = goal.pose
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", Time(), timeout=Duration(seconds=0.2))
        except TransformException:
            return g
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(tf.transform.translation.x)
        pose.pose.position.y = float(tf.transform.translation.y)
        pose.pose.position.z = 0.0
        pose.pose.orientation = tf.transform.rotation
        g.pose = pose
        return g

    def _publish_scores(self, scores):
        arr = EvidenceScoreArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = "map"
        arr.scores = scores
        self.score_pub.publish(arr)

    def _score_row(self, s):
        return {
            "run_id": s.run_id,
            "world": self.world,
            "method": self.method,
            "object_id": s.object_id,
            "object_class": s.object_class,
            "item_id": s.item_id,
            "goal_id": s.goal_id,
            "image_path": s.image_path,
            "q_total": round(float(s.q_total), 4),
            "visibility": round(float(s.visibility), 4),
            "scale_score": round(float(s.scale_score), 4),
            "completeness": round(float(s.completeness), 4),
            "sharpness_score": round(float(s.sharpness_score), 4),
            "exposure_score": round(float(s.exposure_score), 4),
            "angle_score": round(float(s.angle_score), 4),
            "passed": bool(s.passed),
            "failure_reason": s.failure_reason,
            "is_reacquisition": bool(s.is_reacquisition),
        }

    def _item_passed(self, object_id, item_id):
        for row in reversed(self.evidence_rows):
            if row["object_id"] == object_id and row["item_id"] == item_id:
                return str(row["passed"]) == "True" or row["passed"] is True
        return False

    def _goal_required_items(self, goal):
        return list(
            getattr(goal, "expected_items", [])
            or self.items_cfg.get("objects", {}).get(goal.object_class, {}).get("required_items", [])
        )

    def _object_items_passed(self, object_id, item_ids):
        items = [str(item_id) for item_id in item_ids]
        return bool(items) and all(self._item_passed(object_id, item_id) for item_id in items)

    def _write_csv(self, path, rows, fieldnames):
        with path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for row in rows:
                writer.writerow(row)

    def _write_reports(self):
        metrics_dir = self.run_dir / "metrics"
        reports_dir = self.run_dir / "reports"
        self._write_csv(metrics_dir / "evidence_detail.csv", self.evidence_rows, [
            "run_id", "world", "method", "object_id", "object_class", "item_id", "goal_id",
            "image_path", "q_total", "visibility", "scale_score", "completeness",
            "sharpness_score", "exposure_score", "angle_score", "passed", "failure_reason",
            "is_reacquisition",
        ])
        self._write_csv(metrics_dir / "nav_result.csv", self.nav_rows, [
            "run_id", "goal_id", "success", "duration_s", "is_reacquisition",
        ])
        self._write_csv(metrics_dir / "reacquisition_result.csv", self.reacq_rows, [
            "run_id", "reacq_id", "object_id", "item_id", "failure_reason", "x", "y",
            "anchor_x", "anchor_y", "distance_to_anchor",
        ])
        self._write_csv(metrics_dir / "image_metadata.csv", self.image_rows, [
            "run_id", "timestamp", "goal_id", "object_id", "object_class", "viewpoint_name",
            "image_path", "expected_items", "is_reacquisition", "target_confirmed",
            "confirm_confidence", "confirm_bbox_area", "confirm_bbox_x", "confirm_bbox_y",
            "confirm_bbox_w", "confirm_bbox_h", "confirm_center_error", "confirm_touches_edge",
            "confirm_full_view_ok",
        ])
        self._write_csv(metrics_dir / "pose_check.csv", self.pose_check_rows, [
            "run_id", "timestamp", "phase", "goal_id", "object_id", "object_class",
            "is_reacquisition", "nav_success", "nav_status", "frame",
            "goal_x", "goal_y", "goal_yaw_deg",
            "current_x", "current_y", "current_yaw_deg",
            "anchor_x", "anchor_y", "anchor_yaw_deg",
            "position_error_m", "yaw_error_deg", "bearing_error_to_anchor_deg",
            "distance_to_anchor_m", "goal_distance_to_anchor_m", "diagnosis",
        ])

        final = {}
        for row in self.evidence_rows:
            final[(row["object_id"], row["item_id"])] = row
        mission = self._mission_rows()
        for key, row in mission.items():
            final.setdefault(key, row)
        passed = sum(1 for r in final.values() if str(r["passed"]) == "True" or r["passed"] is True)
        mean_q = float(np.mean([float(r["q_total"]) for r in final.values()])) if final else 0.0
        result = {
            "run_id": self.run_id,
            "world": self.world,
            "method": self.method,
            "total_items": len(final),
            "passed_items": passed,
            "failed_items": max(len(final) - passed, 0),
            "evidence_coverage_rate": passed / float(len(final) or 1),
            "mean_quality_score": mean_q,
            "num_reacquisition": len(self.reacq_rows),
            "inspection_time": round(float(getattr(self, "total_time", 0.0)), 3),
            "travel_distance": None,
            "objects": self._objects_report(final),
        }
        (reports_dir / "inspection_report.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        initial_final = {}
        for row in self.evidence_rows:
            if not row["is_reacquisition"]:
                initial_final[(row["object_id"], row["item_id"])] = row
        for key, row in mission.items():
            initial_final.setdefault(key, row)
        passed_before = sum(1 for r in initial_final.values() if str(r["passed"]) == "True" or r["passed"] is True)
        mean_before = float(np.mean([float(r["q_total"]) for r in initial_final.values()])) if initial_final else 0.0
        detector_mode = str(self.experiment.get("detector_mode", self.method))
        pose_mode = str(self.experiment.get("pose_mode", ""))
        anchor_pose_source = str(self.experiment.get("anchor_pose_source", pose_mode))
        self._write_csv(metrics_dir / "experiment_result.csv", [{
            "run_id": self.run_id,
            "world": self.world,
            "method": self.method,
            "detector_mode": detector_mode,
            "anchor_pose_source": anchor_pose_source,
            "total_items": result["total_items"],
            "passed_before_reacq": passed_before,
            "passed_after_reacq": passed,
            "evidence_coverage_before": passed_before / float(len(initial_final) or 1),
            "evidence_coverage_after": result["evidence_coverage_rate"],
            "mean_quality_before": mean_before,
            "mean_quality_after": result["mean_quality_score"],
            "num_reacquisition": result["num_reacquisition"],
            "inspection_time": result["inspection_time"],
            "travel_distance": "",
            "navigation_success": all(r["success"] for r in self.nav_rows) if self.nav_rows else False,
            "report_complete": bool(final) and bool(self.nav_rows),
        }], [
            "run_id", "world", "method", "detector_mode", "anchor_pose_source",
            "total_items", "passed_before_reacq", "passed_after_reacq",
            "evidence_coverage_before", "evidence_coverage_after", "mean_quality_before",
            "mean_quality_after", "num_reacquisition", "inspection_time", "travel_distance",
            "navigation_success", "report_complete",
        ])
        self._write_csv(reports_dir / "inspection_report.csv", self.evidence_rows, [
            "run_id", "world", "method", "object_id", "object_class", "item_id", "goal_id",
            "image_path", "q_total", "visibility", "scale_score", "completeness",
            "sharpness_score", "exposure_score", "angle_score", "passed", "failure_reason",
            "is_reacquisition",
        ])
        md = [
            f"# Inspection Report {self.run_id}",
            "",
            f"- World: {self.world}",
            f"- Method: {self.method}",
            f"- Total items: {result['total_items']}",
            f"- Passed items: {result['passed_items']}",
            f"- Evidence coverage rate: {result['evidence_coverage_rate']:.3f}",
            f"- Reacquisition count: {result['num_reacquisition']}",
            "",
            "## Items",
        ]
        for row in final.values():
            md.append(f"- {row['object_id']} / {row['item_id']}: Q={row['q_total']} passed={row['passed']} reason={row['failure_reason']}")
        (reports_dir / "inspection_report.md").write_text("\n".join(md), encoding="utf-8")

    def _objects_report(self, final):
        objects = {}
        for (object_id, item_id), row in final.items():
            obj = objects.setdefault(object_id, {"object_id": object_id, "object_class": row["object_class"], "items": []})
            obj["items"].append({
                "item_id": item_id,
                "score": row["q_total"],
                "passed": row["passed"],
                "image_path": row["image_path"],
                "failure_reason": row["failure_reason"],
            })
        for obj in objects.values():
            obj["final_status"] = "passed" if all(item["passed"] for item in obj["items"]) else "failed"
        return list(objects.values())

    def _mission_rows(self):
        rows = {}
        for anchor_id, anchor in self.anchors.items():
            object_cfg = self.items_cfg.get("objects", {}).get(anchor.class_name, {})
            for item_id in object_cfg.get("required_items", []):
                rows[(anchor_id, item_id)] = {
                    "run_id": self.run_id,
                    "world": self.world,
                    "method": self.method,
                    "object_id": anchor_id,
                    "object_class": anchor.class_name,
                    "item_id": item_id,
                    "goal_id": "",
                    "image_path": "",
                    "q_total": 0.0,
                    "visibility": 0.0,
                    "scale_score": 0.0,
                    "completeness": 0.0,
                    "sharpness_score": 0.0,
                    "exposure_score": 0.0,
                    "angle_score": 0.0,
                    "passed": False,
                    "failure_reason": "not_inspected",
                    "is_reacquisition": False,
                }
        return rows


def main():
    rclpy.init()
    node = TaskManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
