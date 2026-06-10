import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import rclpy
import yaml
from airport_inspection_msgs.msg import InspectionGoal, InspectionGoalArray, SemanticAnchorArray
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


@dataclass
class CandidateEvaluation:
    anchor_id: str
    class_name: str
    viewpoint_name: str
    x: float
    y: float
    yaw: float
    distance: float
    angle_offset: float
    valid: bool = True
    reject_reason: str = ""
    map_score: float = 0.0
    obstacle_score: float = 0.0
    path_score: float = 0.0
    view_score: float = 0.0
    priority_score: float = 0.0
    total_score: float = 0.0


class ObservationViewpointGenerator(Node):
    SAFE_DIST = 2.0

    def __init__(self):
        super().__init__("observation_viewpoint_generator")
        self.declare_parameter("experiment_config", "")
        self.declare_parameter("map_yaml", "")
        self.declare_parameter("anchor_topic", "/semantic_anchors")

        exp_cfg = self.get_parameter("experiment_config").value
        map_yaml = self.get_parameter("map_yaml").value
        self._map_info = self._load_map(map_yaml) if map_yaml else None
        self._cfg = self._load_config(exp_cfg)
        self._objects = self._cfg.get("objects", [])
        self._objects_by_id = {str(obj.get("anchor_id", "")): obj for obj in self._objects}

        safety = self._cfg.get("observation_safety", {})
        self._publish_once = bool(safety.get("publish_once", True))
        self._map_margin_m = float(safety.get("map_margin_m", 0.8))
        self._candidate_clearance_m = float(safety.get("candidate_clearance_m", 0.65))
        self._path_clearance_m = float(safety.get("path_clearance_m", 0.55))
        self._object_clearance_m = float(safety.get("object_clearance_m", 1.6))
        self._same_class_ambiguity_margin_m = float(safety.get("same_class_ambiguity_margin_m", 0.2))
        self._approach_start = safety.get("approach_start", {"x": 0.0, "y": 0.0})
        self._safe_region = safety.get("safe_region", {})

        scoring = self._cfg.get("observation_scoring", {})
        self._use_manual_observation_goals = bool(self._cfg.get("use_manual_observation_goals", False))
        self._score_threshold = float(scoring.get("score_threshold", 0.62))
        self._top_k_per_anchor = int(scoring.get("top_k_per_anchor", 3))
        self._ideal_distance_m = float(scoring.get("ideal_distance_m", 2.4))
        self._min_distance_m = float(scoring.get("min_distance_m", 1.8))
        self._max_distance_m = float(scoring.get("max_distance_m", 3.2))
        self._ideal_bbox_area_ratio = float(scoring.get("ideal_bbox_area_ratio", 0.12))
        self._min_bbox_area_ratio = float(scoring.get("min_bbox_area_ratio", 0.04))
        self._max_bbox_area_ratio = float(scoring.get("max_bbox_area_ratio", 0.22))
        self._camera_hfov_deg = float(scoring.get("camera_hfov_deg", 69.0))
        self._camera_vfov_deg = float(scoring.get("camera_vfov_deg", 42.0))
        self._candidate_radii_m = [float(v) for v in scoring.get("candidate_radii_m", [2.0, 2.4, 2.8])]
        self._candidate_angles_deg = [float(v) for v in scoring.get("candidate_angles_deg", [0, -20, 20, -40, 40])]
        self._weights = scoring.get(
            "weights",
            {
                "map": 0.25,
                "obstacle": 0.25,
                "path": 0.25,
                "view": 0.20,
                "priority": 0.05,
            },
        )
        self._published_anchor_key = None

        goals_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._goals_pub = self.create_publisher(InspectionGoalArray, "/initial_inspection_goals", goals_qos)
        self._marker_pub = self.create_publisher(MarkerArray, "/inspection_goal_markers", 10)
        anchor_topic = self.get_parameter("anchor_topic").value
        self.create_subscription(SemanticAnchorArray, anchor_topic, self._anchors_cb, 10)

    def _load_config(self, path):
        if not path:
            self.get_logger().warn("No experiment_config, using defaults")
            return {}
        return yaml.safe_load(Path(path).read_text()) or {}

    def _load_map(self, map_yaml_path):
        yaml_path = Path(str(map_yaml_path))
        if not yaml_path.exists():
            self.get_logger().warn(f"Map yaml not found: {yaml_path}")
            return None
        cfg = yaml.safe_load(yaml_path.read_text()) or {}
        image_path = Path(str(cfg.get("image", "")))
        if not image_path.is_absolute():
            image_path = yaml_path.parent / image_path
        try:
            image = self._read_pgm(image_path)
        except Exception as exc:
            self.get_logger().warn(f"Failed to read map PGM: {exc}")
            return None
        resolution = float(cfg.get("resolution", 0.05))
        origin = cfg.get("origin", [0.0, 0.0, 0.0])
        negate = int(cfg.get("negate", 0))
        free_thresh = float(cfg.get("free_thresh", 0.25))
        if negate:
            occ = image.astype(np.float32) / 255.0
        else:
            occ = (255.0 - image.astype(np.float32)) / 255.0
        free = occ <= free_thresh
        info = {
            "free": free,
            "resolution": resolution,
            "origin_x": float(origin[0]),
            "origin_y": float(origin[1]),
            "width": int(image.shape[1]),
            "height": int(image.shape[0]),
        }
        self.get_logger().info(
            f"Loaded validation map: {image_path.name}, "
            f"size={info['width']}x{info['height']}, "
            f"origin=({info['origin_x']},{info['origin_y']})"
        )
        return info

    def _read_pgm(self, path):
        with path.open("rb") as f:
            magic = f.readline().strip()
            if magic != b"P5":
                raise RuntimeError(f"Unsupported PGM format {path}: {magic!r}")
            tokens = []
            while len(tokens) < 3:
                line = f.readline().split(b"#", 1)[0]
                tokens.extend(line.split())
            width, height, maxval = [int(x) for x in tokens[:3]]
            if maxval > 255:
                raise RuntimeError(f"Unsupported maxval {maxval} in {path}")
            data = np.frombuffer(f.read(width * height), dtype=np.uint8)
            if data.size != width * height:
                raise RuntimeError(f"PGM size mismatch {path}")
            return data.reshape((height, width))

    def _point_inside_map(self, x, y, margin=0.0):
        if self._map_info is None:
            return True
        origin_x = self._map_info["origin_x"]
        origin_y = self._map_info["origin_y"]
        res = self._map_info["resolution"]
        w = self._map_info["width"]
        h = self._map_info["height"]
        min_x = origin_x + margin
        min_y = origin_y + margin
        max_x = origin_x + w * res - margin
        max_y = origin_y + h * res - margin
        return min_x <= x <= max_x and min_y <= y <= max_y

    def _cell_free(self, x, y):
        if self._map_info is None:
            return True
        origin_x = self._map_info["origin_x"]
        origin_y = self._map_info["origin_y"]
        res = self._map_info["resolution"]
        w = self._map_info["width"]
        h = self._map_info["height"]
        mx = int(math.floor((x - origin_x) / res))
        my = int(math.floor((y - origin_y) / res))
        if mx < 0 or my < 0 or mx >= w or my >= h:
            return False
        row = h - 1 - my
        return bool(self._map_info["free"][row, mx])

    def _area_free(self, x, y, radius):
        if radius <= 0.0:
            return self._cell_free(x, y)
        step = max(0.05, self._map_info["resolution"] if self._map_info else 0.05)
        samples = int(math.ceil(radius / step))
        for ix in range(-samples, samples + 1):
            for iy in range(-samples, samples + 1):
                dx = ix * step
                dy = iy * step
                if dx * dx + dy * dy <= radius * radius:
                    if not self._cell_free(x + dx, y + dy):
                        return False
        return True

    def _inside_safe_region(self, x, y):
        if not self._safe_region:
            return True
        min_x = float(self._safe_region.get("min_x", -1.0e9))
        max_x = float(self._safe_region.get("max_x", 1.0e9))
        min_y = float(self._safe_region.get("min_y", -1.0e9))
        max_y = float(self._safe_region.get("max_y", 1.0e9))
        return min_x <= x <= max_x and min_y <= y <= max_y

    def _distance_to_nearest_object(self, x, y):
        best = float("inf")
        for obj in self._objects:
            pose = obj.get("pose", {})
            ox = float(pose.get("x", 0.0))
            oy = float(pose.get("y", 0.0))
            best = min(best, math.hypot(x - ox, y - oy))
        return best if math.isfinite(best) else 999.0

    def _ambiguous_same_class_object(self, c, anchor):
        target_distance = float(c.distance)
        for obj in self._objects:
            anchor_id = str(obj.get("anchor_id", ""))
            if anchor_id == str(anchor.anchor_id):
                continue
            if str(obj.get("class_name", "")) != str(anchor.class_name):
                continue
            pose = obj.get("pose", {})
            ox = float(pose.get("x", 0.0))
            oy = float(pose.get("y", 0.0))
            other_distance = math.hypot(c.x - ox, c.y - oy)
            if other_distance <= target_distance + self._same_class_ambiguity_margin_m:
                return True
        return False

    def _path_clear(self, sx, sy, gx, gy):
        dist = math.hypot(gx - sx, gy - sy)
        steps = max(1, int(math.ceil(dist / 0.15)))
        for i in range(steps + 1):
            t = i / float(steps)
            x = sx + (gx - sx) * t
            y = sy + (gy - sy) * t
            if not self._point_inside_map(x, y, self._map_margin_m):
                return False, "PATH_OUT_OF_MAP"
            if not self._area_free(x, y, self._path_clearance_m):
                return False, "PATH_NOT_CLEAR"
        return True, ""

    def _hard_reject_candidate(self, c, anchor):
        if not self._point_inside_map(c.x, c.y, self._map_margin_m):
            return "OUT_OF_MAP"
        if not self._inside_safe_region(c.x, c.y):
            return "OUT_OF_SAFE_REGION"
        if not self._area_free(c.x, c.y, self._candidate_clearance_m):
            return "CANDIDATE_NOT_CLEAR"
        nearest_object = self._distance_to_nearest_object(c.x, c.y)
        if nearest_object < self._object_clearance_m:
            return "TOO_CLOSE_TO_OBJECT"
        sx = float(self._approach_start.get("x", 0.0))
        sy = float(self._approach_start.get("y", 0.0))
        path_ok, reason = self._path_clear(sx, sy, c.x, c.y)
        if not path_ok and reason == "PATH_OUT_OF_MAP":
            return reason
        if c.distance < self._min_distance_m:
            return "TOO_CLOSE_FOR_VIEW"
        if c.distance > self._max_distance_m:
            return "TOO_FAR_FOR_VIEW"
        if self._ambiguous_same_class_object(c, anchor):
            return "AMBIGUOUS_SAME_CLASS_OBJECT"
        return ""

    def _score_map(self, c):
        if not self._area_free(c.x, c.y, self._candidate_clearance_m):
            return 0.0
        radii = [self._candidate_clearance_m, 0.8, 1.0, 1.2]
        passed = 0
        for radius in radii:
            if self._area_free(c.x, c.y, radius):
                passed += 1
        return passed / float(len(radii))

    def _score_obstacle(self, c):
        nearest = self._distance_to_nearest_object(c.x, c.y)
        lo = self._object_clearance_m
        hi = self._object_clearance_m + 1.2
        if nearest <= lo:
            return 0.0
        if nearest >= hi:
            return 1.0
        return (nearest - lo) / max(hi - lo, 1e-6)

    def _score_path(self, c):
        sx = float(self._approach_start.get("x", 0.0))
        sy = float(self._approach_start.get("y", 0.0))
        path_ok, _ = self._path_clear(sx, sy, c.x, c.y)
        if not path_ok:
            return 0.0
        score = 0.7
        if self._path_clearance_m + 0.4 > self._path_clearance_m:
            dist = math.hypot(c.x - sx, c.y - sy)
            steps = max(1, int(math.ceil(dist / 0.15)))
            wide_clear = True
            for i in range(steps + 1):
                t = i / float(steps)
                x = sx + (c.x - sx) * t
                y = sy + (c.y - sy) * t
                if not self._area_free(x, y, self._path_clearance_m + 0.4):
                    wide_clear = False
                    break
            if wide_clear:
                score = 1.0
        motion_bonus = max(0.0, 1.0 - math.hypot(c.x - sx, c.y - sy) / 6.0) * 0.05
        return clamp(score + motion_bonus, 0.0, 1.0)

    def _estimate_bbox_area_ratio(self, distance, anchor):
        obj_cfg = self._objects_by_id.get(str(anchor.anchor_id), {})
        size = obj_cfg.get("size", {})
        tire_height = float(size.get("z", 0.68))
        vfov_deg = self._camera_vfov_deg if self._camera_vfov_deg > 1e-3 else self._camera_hfov_deg
        vfov_rad = math.radians(vfov_deg)
        if distance <= 1e-6 or vfov_rad <= 1e-6:
            return 1.0
        bbox_h_ratio = tire_height / float(2.0 * distance * math.tan(vfov_rad * 0.5))
        return max(0.0, bbox_h_ratio * bbox_h_ratio * 0.75)

    def _score_view(self, c, anchor):
        bbox_area_ratio = self._estimate_bbox_area_ratio(c.distance, anchor)
        if bbox_area_ratio <= 0.0:
            scale_score = 0.0
        elif bbox_area_ratio < self._min_bbox_area_ratio:
            scale_score = clamp(bbox_area_ratio / max(self._min_bbox_area_ratio, 1e-6), 0.0, 1.0)
        elif bbox_area_ratio > self._max_bbox_area_ratio:
            scale_score = clamp(self._max_bbox_area_ratio / bbox_area_ratio, 0.0, 1.0)
        else:
            span = max(
                self._max_bbox_area_ratio - self._min_bbox_area_ratio,
                1e-6,
            )
            scale_score = clamp(
                1.0 - abs(bbox_area_ratio - self._ideal_bbox_area_ratio) / span,
                0.0,
                1.0,
            )

        offset_deg = abs(math.degrees(c.angle_offset))
        half_hfov = self._camera_hfov_deg * 0.5
        if offset_deg <= 20.0:
            angle_score = 1.0
        elif offset_deg <= 40.0:
            angle_score = 0.8
        elif offset_deg <= half_hfov:
            angle_score = 0.55
        else:
            angle_score = 0.2
        return clamp(0.7 * scale_score + 0.3 * angle_score, 0.0, 1.0)

    def _score_priority(self, c):
        distance_score = math.exp(-abs(c.distance - self._ideal_distance_m) / max(0.6, self._ideal_distance_m * 0.4))
        angle_score = max(0.0, 1.0 - abs(math.degrees(c.angle_offset)) / 90.0)
        return clamp(0.6 * distance_score + 0.4 * angle_score, 0.0, 1.0)

    def _evaluate_candidate(self, c, anchor):
        reject_reason = self._hard_reject_candidate(c, anchor)
        if reject_reason:
            c.valid = False
            c.reject_reason = reject_reason
            c.total_score = 0.0
            return c

        c.map_score = self._score_map(c)
        c.obstacle_score = self._score_obstacle(c)
        c.path_score = self._score_path(c)
        c.view_score = self._score_view(c, anchor)
        c.priority_score = self._score_priority(c)
        c.total_score = (
            float(self._weights.get("map", 0.25)) * c.map_score
            + float(self._weights.get("obstacle", 0.25)) * c.obstacle_score
            + float(self._weights.get("path", 0.25)) * c.path_score
            + float(self._weights.get("view", 0.20)) * c.view_score
            + float(self._weights.get("priority", 0.05)) * c.priority_score
        )
        if c.total_score < self._score_threshold:
            c.valid = False
            c.reject_reason = f"LOW_SCORE:{c.total_score:.2f}"
        return c

    def _candidate_viewpoints(self, anchor):
        candidates = []
        ox = float(anchor.pose_map.position.x)
        oy = float(anchor.pose_map.position.y)
        target_yaw = quaternion_to_yaw(anchor.pose_map.orientation)
        for radius in self._candidate_radii_m:
            for angle_deg in self._candidate_angles_deg:
                angle_offset = math.radians(float(angle_deg))
                angle = target_yaw + math.pi + angle_offset
                gx = ox + math.cos(angle) * radius
                gy = oy + math.sin(angle) * radius
                yaw = math.atan2(oy - gy, ox - gx)
                candidates.append(
                    CandidateEvaluation(
                        anchor_id=str(anchor.anchor_id),
                        class_name=str(anchor.class_name),
                        viewpoint_name=f"d{radius:.1f}_a{int(angle_deg)}",
                        x=float(gx),
                        y=float(gy),
                        yaw=float(yaw),
                        distance=float(radius),
                        angle_offset=float(angle_offset),
                    )
                )
        return candidates

    def _manual_goals_for_anchor(self, anchor):
        obj_cfg = self._objects_by_id.get(str(anchor.anchor_id), {})
        manual_goals = obj_cfg.get("manual_observation_goals", [])
        goals = []
        ox = float(anchor.pose_map.position.x)
        oy = float(anchor.pose_map.position.y)
        for idx, item in enumerate(manual_goals):
            x = float(item.get("x", ox))
            y = float(item.get("y", oy))
            yaw_deg = float(item.get("yaw_deg", 0.0))
            yaw = math.radians(yaw_deg)
            name = str(item.get("name", f"manual_{idx:02d}"))
            priority = int(item.get("priority", idx))

            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            q = yaw_to_quaternion(yaw)
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q

            goal = InspectionGoal()
            goal.header = pose.header
            goal.goal_id = f"{anchor.anchor_id}_{name}"
            goal.object_id = anchor.anchor_id
            goal.object_class = anchor.class_name
            goal.viewpoint_name = name
            goal.pose = pose
            goal.expected_distance = float(math.hypot(x - ox, y - oy))
            goal.expected_angle = yaw
            goal.priority = priority
            goals.append(goal)
        return goals

    def _manual_candidates_for_anchor(self, anchor):
        obj_cfg = self._objects_by_id.get(str(anchor.anchor_id), {})
        manual_goals = obj_cfg.get("manual_observation_goals", [])
        candidates = []
        ox = float(anchor.pose_map.position.x)
        oy = float(anchor.pose_map.position.y)
        target_yaw = quaternion_to_yaw(anchor.pose_map.orientation)
        for idx, item in enumerate(manual_goals):
            x = float(item.get("x", ox))
            y = float(item.get("y", oy))
            yaw = math.radians(float(item.get("yaw_deg", 0.0)))
            distance = float(math.hypot(x - ox, y - oy))
            bearing = math.atan2(y - oy, x - ox)
            angle_offset = (bearing - (target_yaw + math.pi) + math.pi) % (2.0 * math.pi) - math.pi
            candidates.append(
                CandidateEvaluation(
                    anchor_id=str(anchor.anchor_id),
                    class_name=str(anchor.class_name),
                    viewpoint_name=str(item.get("name", f"manual_{idx:02d}")),
                    x=x,
                    y=y,
                    yaw=yaw,
                    distance=distance,
                    angle_offset=angle_offset,
                    valid=True,
                    total_score=1.0 - idx * 0.01,
                )
            )
        return candidates

    def _anchors_cb(self, msg):
        if not msg.anchors:
            return
        anchor_key = tuple(
            sorted(
                (
                    a.anchor_id,
                    round(a.pose_map.position.x, 3),
                    round(a.pose_map.position.y, 3),
                )
                for a in msg.anchors
            )
        )
        if self._publish_once and self._published_anchor_key == anchor_key:
            return

        all_goals = []
        selected_candidates = []

        for anchor in msg.anchors:
            manual_goals = self._manual_goals_for_anchor(anchor) if self._use_manual_observation_goals else []
            if manual_goals:
                all_goals.extend(manual_goals)
                selected_candidates.extend(self._manual_candidates_for_anchor(anchor))
                self.get_logger().info(
                    f"{anchor.anchor_id}: loaded {len(manual_goals)} manual observation goals"
                )
                continue

            raw_candidates = self._candidate_viewpoints(anchor)
            evaluated = [self._evaluate_candidate(c, anchor) for c in raw_candidates]
            valid_candidates = [c for c in evaluated if c.valid]
            valid_candidates.sort(key=lambda c: c.total_score, reverse=True)
            selected = valid_candidates[: self._top_k_per_anchor]

            self.get_logger().info(
                f"{anchor.anchor_id}: generated={len(raw_candidates)} "
                f"valid={len(valid_candidates)} selected={len(selected)}"
            )

            for candidate in evaluated:
                if candidate.valid:
                    continue
                self.get_logger().warn(
                    f"REJECT {candidate.anchor_id} {candidate.viewpoint_name} "
                    f"reason={candidate.reject_reason} total={candidate.total_score:.2f} "
                    f"map={candidate.map_score:.2f} obstacle={candidate.obstacle_score:.2f} "
                    f"path={candidate.path_score:.2f} view={candidate.view_score:.2f} "
                    f"priority={candidate.priority_score:.2f}"
                )

            if not selected:
                self.get_logger().warn(f"No scored candidates selected for {anchor.anchor_id}")
                continue

            for rank, candidate in enumerate(selected):
                self.get_logger().info(
                    f"SELECT {candidate.anchor_id} {candidate.viewpoint_name} "
                    f"total={candidate.total_score:.2f} map={candidate.map_score:.2f} "
                    f"obstacle={candidate.obstacle_score:.2f} path={candidate.path_score:.2f} "
                    f"view={candidate.view_score:.2f} priority={candidate.priority_score:.2f} "
                    f"pose=({candidate.x:.2f},{candidate.y:.2f},{math.degrees(candidate.yaw):.0f})"
                )

                pose = PoseStamped()
                pose.header = msg.header
                pose.pose.position.x = candidate.x
                pose.pose.position.y = candidate.y
                pose.pose.position.z = 0.0
                q = yaw_to_quaternion(candidate.yaw)
                pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q

                goal = InspectionGoal()
                goal.header = msg.header
                goal.goal_id = f"{anchor.anchor_id}_{candidate.viewpoint_name}"
                goal.object_id = anchor.anchor_id
                goal.object_class = anchor.class_name
                goal.viewpoint_name = candidate.viewpoint_name
                goal.pose = pose
                goal.expected_distance = candidate.distance
                goal.expected_angle = candidate.yaw
                goal.priority = rank
                all_goals.append(goal)
                selected_candidates.append(candidate)

        if not all_goals:
            self.get_logger().warn("No valid observation candidates generated")
            return

        all_goals.sort(key=self._goal_sort_key)
        goals_msg = InspectionGoalArray()
        goals_msg.header = msg.header
        goals_msg.goals = all_goals
        self._goals_pub.publish(goals_msg)
        self._publish_markers(selected_candidates, msg.header)
        self._published_anchor_key = anchor_key
        self.get_logger().info(
            f"Published {len(all_goals)} scored observation candidates "
            f"({len(msg.anchors)} anchors)"
        )

    def _view_priority(self, name):
        if "_a0" in name:
            return 0
        if "_a-20" in name or "_a20" in name:
            return 1
        if "_a-40" in name or "_a40" in name:
            return 2
        return 3

    def _goal_sort_key(self, g):
        return (g.object_id, g.priority, g.viewpoint_name)

    def _publish_markers(self, candidates, header):
        markers = MarkerArray()
        marker_id = 0
        for candidate in candidates:
            color = (0.1, 0.9, 0.2)
            if candidate.total_score < 0.8:
                color = (0.95, 0.85, 0.2)

            marker = Marker()
            marker.header = header
            marker.ns = "inspection_goals"
            marker.id = marker_id
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.pose.position.x = candidate.x
            marker.pose.position.y = candidate.y
            marker.pose.position.z = 0.0
            q = yaw_to_quaternion(candidate.yaw)
            marker.pose.orientation.x, marker.pose.orientation.y, marker.pose.orientation.z, marker.pose.orientation.w = q
            marker.scale.x = 0.35
            marker.scale.y = 0.06
            marker.scale.z = 0.06
            marker.color.a = 0.9
            marker.color.r = color[0]
            marker.color.g = color[1]
            marker.color.b = color[2]
            markers.markers.append(marker)
            marker_id += 1

            text = Marker()
            text.header = header
            text.ns = "inspection_goal_scores"
            text.id = marker_id
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = candidate.x
            text.pose.position.y = candidate.y
            text.pose.position.z = 0.35
            text.scale.z = 0.18
            text.color.a = 0.95
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.text = f"{candidate.viewpoint_name} {candidate.total_score:.2f}"
            markers.markers.append(text)
            marker_id += 1
        self._marker_pub.publish(markers)


def main():
    rclpy.init()
    node = ObservationViewpointGenerator()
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
