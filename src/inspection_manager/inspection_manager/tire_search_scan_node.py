import math
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from airport_inspection_msgs.msg import SemanticAnchorArray
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


DEFAULT_SEARCH_WAYPOINTS = [
    {"id": "apron_entry", "x": 0.0, "y": -5.5, "yaw": -1.57, "scan_duration_s": 8.0},
    {"id": "tire_standoff", "x": 2.4, "y": -9.2, "yaw": 0.0, "scan_duration_s": 20.0},
    {"id": "tire_side_sweep", "x": 4.7, "y": -7.7, "yaw": -1.57, "scan_duration_s": 12.0},
]


class TireSearchScanNode(Node):
    def __init__(self):
        super().__init__("tire_search_scan_node")

        self.declare_parameter("enabled", True)
        self.declare_parameter("target_class", "tire")
        self.declare_parameter("experiment_config", "")
        self.declare_parameter("min_anchor_confidence", 0.25)
        self.declare_parameter("max_search_time_s", 90.0)
        self.declare_parameter("angular_speed", 0.25)
        self.declare_parameter("linear_speed", 0.0)
        self.declare_parameter("spin_duration_s", 12.0)
        self.declare_parameter("mode", "nav_patrol")
        self.declare_parameter("patrol_linear_speed", 0.3)
        self.declare_parameter("patrol_duration_s", 12.0)
        self.declare_parameter("patrol_num_cycles", 3)
        self.declare_parameter("anchor_stable_seconds", 1.0)
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("stop_on_anchor", True)
        self.declare_parameter("anchor_topic", "/semantic_anchors")

        self._enabled = bool(self.get_parameter("enabled").value)
        self._target_class = self.get_parameter("target_class").value
        self._experiment_config_path = str(self.get_parameter("experiment_config").value)
        self._min_confidence = float(self.get_parameter("min_anchor_confidence").value)
        self._max_search_time = float(self.get_parameter("max_search_time_s").value)
        self._angular_speed = float(self.get_parameter("angular_speed").value)
        self._spin_duration = float(self.get_parameter("spin_duration_s").value)
        self._mode = self.get_parameter("mode").value
        self._anchor_stable = float(self.get_parameter("anchor_stable_seconds").value)
        self._pub_rate = float(self.get_parameter("publish_rate_hz").value)
        self._stop_on_anchor = bool(self.get_parameter("stop_on_anchor").value)
        self._anchor_topic = self.get_parameter("anchor_topic").value
        self._search_cfg = self._load_search_config(self._experiment_config_path)
        self._waypoints = self._search_cfg.get("waypoints", DEFAULT_SEARCH_WAYPOINTS)
        self._scan_at_start = float(self._search_cfg.get("scan_at_start_s", 0.0))
        self._accept_anchor_after_waypoint_index = int(self._search_cfg.get("accept_anchor_after_waypoint_index", -1))

        self._anchor_seen = False
        self._anchor_first_time = 0.0
        self._pending_anchor = None
        self._pending_anchor_time = 0.0
        self._start_time = time.monotonic()
        self._state = "INIT"
        self._last_published_state = ""
        self._phase_start = self._start_time
        self._current_phase = None
        self._waypoint_idx = 0
        self._stopped = False
        self._nav_goal_handle = None
        self._nav_busy = False
        self._cancel_requested = False
        self._last_attempted_waypoint_idx = -1
        self._last_nav_wait_log = 0.0

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        state_qos = QoSProfile(depth=10)
        state_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._state_pub = self.create_publisher(String, "/search_scan_state", state_qos)
        self._marker_pub = self.create_publisher(MarkerArray, "/search_patrol_markers", 10)
        self._nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")

        self.create_subscription(
            SemanticAnchorArray, self._anchor_topic, self._anchor_cb, 10
        )

        if not self._enabled:
            self.get_logger().info("Search/scan disabled")
            self._set_state("STOPPED")
            self._stopped = True
            self._stop_robot()
            return

        self._set_state("WAITING_FOR_ANCHOR")
        self._current_phase = "SPIN" if self._scan_at_start > 0.0 else "READY_NAV"
        self._phase_start = self._start_time

        self.get_logger().info(
            f"Configured tire search started: mode={self._mode}, "
            f"waypoints={len(self._waypoints)}, "
            f"max={self._max_search_time:.0f}s"
        )

        period = 1.0 / self._pub_rate
        self._timer = self.create_timer(period, self._tick)
        self._publish_search_markers()

    def _load_search_config(self, path):
        if not path:
            return {}
        try:
            cfg = yaml.safe_load(Path(path).read_text()) or {}
        except Exception as exc:
            self.get_logger().warn(f"Failed to load experiment_config for search: {exc}")
            return {}

        search = cfg.get("search", {}) or {}
        waypoints = []
        for idx, wp in enumerate(search.get("waypoints", []) or []):
            pose = wp.get("pose", {}) or {}
            try:
                waypoints.append({
                    "id": str(wp.get("id", f"search_wp_{idx}")),
                    "x": float(pose.get("x", wp.get("x"))),
                    "y": float(pose.get("y", wp.get("y"))),
                    "yaw": float(pose.get("yaw", wp.get("yaw", 0.0))),
                    "scan_duration_s": float(wp.get("scan_duration_s", search.get("scan_duration_s", self._spin_duration))),
                })
            except (TypeError, ValueError) as exc:
                self.get_logger().warn(f"Skipping invalid search waypoint {idx}: {exc}")
        if waypoints:
            search["waypoints"] = waypoints
        return search

    def _anchor_cb(self, msg):
        now = time.monotonic()
        for anchor in msg.anchors:
            if anchor.class_name == self._target_class and anchor.confidence >= self._min_confidence:
                if not self._gate_open():
                    self._cache_pending_anchor(anchor, now)
                    return
                self._accept_anchor(anchor, now, "First tire anchor")
                return

    def _gate_open(self):
        return self._last_attempted_waypoint_idx >= self._accept_anchor_after_waypoint_index

    def _cache_pending_anchor(self, anchor, now):
        self._pending_anchor = {
            "confidence": float(anchor.confidence),
            "x": float(anchor.pose_map.position.x),
            "y": float(anchor.pose_map.position.y),
        }
        self._pending_anchor_time = now
        self.get_logger().info(
            f"Cached tire anchor before search gate: conf={anchor.confidence:.3f}, "
            f"pose=({anchor.pose_map.position.x:.2f}, {anchor.pose_map.position.y:.2f}), "
            f"last_waypoint={self._last_attempted_waypoint_idx}, "
            f"required_waypoint={self._accept_anchor_after_waypoint_index}",
            throttle_duration_sec=5.0,
        )

    def _accept_anchor(self, anchor, now, prefix):
        if self._anchor_seen:
            return
        self._anchor_first_time = now
        self._anchor_seen = True
        self.get_logger().info(
            f"{prefix}: conf={anchor.confidence:.3f}, "
            f"pose=({anchor.pose_map.position.x:.2f}, "
            f"{anchor.pose_map.position.y:.2f})"
        )

    def _accept_pending_anchor(self, now):
        if self._anchor_seen or self._pending_anchor is None or not self._gate_open():
            return
        self._anchor_first_time = now
        self._anchor_seen = True
        age = now - self._pending_anchor_time
        self.get_logger().info(
            "Accepting cached tire anchor after search gate opened: "
            f"conf={self._pending_anchor['confidence']:.3f}, "
            f"pose=({self._pending_anchor['x']:.2f}, {self._pending_anchor['y']:.2f}), "
            f"age={age:.1f}s"
        )

    def _set_state(self, state):
        self._state = state
        if state != self._last_published_state:
            self._last_published_state = state
            self._state_pub.publish(String(data=state))

    def _publish_state(self):
        self._state_pub.publish(String(data=self._state))

    def _stop_robot(self):
        self._cmd_pub.publish(Twist())

    def _finish(self, state):
        self._set_state(state)
        self._stopped = True
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
        self._stop_robot()
        if self._nav_goal_handle is not None:
            self._nav_goal_handle.cancel_goal_async()

    def _tick(self):
        if self._stopped or not self._enabled:
            return

        now = time.monotonic()
        elapsed = now - self._start_time
        self._publish_state()
        self._accept_pending_anchor(now)

        if self._anchor_seen:
            stable_for = now - self._anchor_first_time
            self._set_state("ANCHOR_CANDIDATE")
            self._cancel_search_goal()
            self._nav_busy = False
            if self._stop_on_anchor and stable_for >= self._anchor_stable:
                self.get_logger().info(
                    f"Anchor stable {stable_for:.1f}s, search done after {elapsed:.1f}s"
                )
                self._finish("FOUND_ANCHOR")
            else:
                self._stop_robot()
            return

        if elapsed > self._max_search_time:
            self.get_logger().warn(f"Search timed out after {elapsed:.1f}s")
            self._finish("TIMEOUT")
            return

        if self._nav_busy:
            self._publish_search_markers()
            return

        self._execute_search(now)
        self._publish_search_markers()

    def _execute_search(self, now):
        phase_elapsed = now - self._phase_start

        if self._current_phase == "SPIN":
            self._set_state("SCANNING")
            scan_duration = self._current_scan_duration()
            if phase_elapsed < scan_duration:
                self._publish_cmd(self._angular_speed, 0.0)
                return
            self._send_nav_waypoint()
            return

        if self._current_phase == "READY_NAV":
            self._send_nav_waypoint()
            return

        if self._current_phase == "NAV_TO_WAYPOINT":
            self._set_state("PATROLLING")
            return

        if self._current_phase == "POST_NAV_SCAN":
            self._set_state("SCANNING")
            scan_duration = self._current_scan_duration()
            if phase_elapsed < scan_duration:
                self._publish_cmd(self._angular_speed, 0.0)
                return
            self._waypoint_idx += 1
            if self._waypoint_idx >= len(self._waypoints):
                self._finish("TIMEOUT")
                return
            self._send_nav_waypoint()
            return

    def _send_nav_waypoint(self):
        if self._waypoint_idx >= len(self._waypoints):
            self._finish("TIMEOUT")
            return

        waypoint = self._waypoints[self._waypoint_idx]
        x = float(waypoint["x"])
        y = float(waypoint["y"])
        yaw = float(waypoint["yaw"])
        waypoint_id = waypoint.get("id", f"search_wp_{self._waypoint_idx}")

        try:
            nav_ready = self._nav_client.wait_for_server(timeout_sec=0.2)
        except RCLError:
            return

        if not nav_ready:
            now = time.monotonic()
            self._set_state("WAITING_FOR_NAV2")
            self._stop_robot()
            if now - self._last_nav_wait_log > 3.0:
                self._last_nav_wait_log = now
                self.get_logger().info(
                    "Waiting for Nav2 /navigate_to_pose action server before "
                    f"sending search waypoint {self._waypoint_idx + 1}/{len(self._waypoints)} "
                    f"{waypoint_id}"
                )
            return

        self._current_phase = "NAV_TO_WAYPOINT"
        self._set_state("PATROLLING")
        self._nav_busy = True
        self._last_nav_wait_log = 0.0

        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        qy = math.sin(float(yaw) * 0.5)
        qw = math.cos(float(yaw) * 0.5)
        pose.pose.orientation.z = qy
        pose.pose.orientation.w = qw
        goal_msg.pose = pose

        self.get_logger().info(
            f"Search waypoint {self._waypoint_idx + 1}/{len(self._waypoints)} "
            f"{waypoint_id}: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}"
        )

        send_future = self._nav_client.send_goal_async(
            goal_msg, feedback_callback=self._nav_feedback_cb
        )
        send_future.add_done_callback(self._nav_goal_response_cb)

    def _nav_feedback_cb(self, msg):
        pass

    def _nav_goal_response_cb(self, future):
        handle = future.result()
        if self._stopped:
            return
        if not handle.accepted:
            self.get_logger().warn(
                f"Nav2 rejected waypoint {self._waypoint_idx + 1}, skipping"
            )
            self._nav_busy = False
            self._waypoint_idx += 1
            if self._waypoint_idx >= len(self._waypoints):
                self._finish("TIMEOUT")
            else:
                self._send_nav_waypoint()
            return

        self._nav_goal_handle = handle
        if self._anchor_seen:
            self._cancel_search_goal()
            return
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._nav_result_cb)

    def _nav_result_cb(self, future):
        result = future.result()
        if self._stopped or self._anchor_seen:
            return
        success = result is not None and int(result.status) == GoalStatus.STATUS_SUCCEEDED
        self._last_attempted_waypoint_idx = self._waypoint_idx
        self._nav_goal_handle = None
        self._nav_busy = False

        if success:
            self.get_logger().info(
                f"Reached waypoint {self._waypoint_idx + 1}"
            )
        else:
            nav_status = int(result.status) if result else -1
            self.get_logger().warn(
                f"Nav2 failed waypoint {self._waypoint_idx + 1}: status={nav_status}"
            )

        self._current_phase = "POST_NAV_SCAN"
        self._phase_start = time.monotonic()

    def _cancel_search_goal(self):
        if self._nav_goal_handle is None or self._cancel_requested:
            return
        self._cancel_requested = True
        self.get_logger().info("Canceling active search waypoint before inspection starts")
        self._nav_goal_handle.cancel_goal_async()

    def _current_scan_duration(self):
        if self._current_phase == "SPIN":
            return self._scan_at_start or self._spin_duration
        if 0 <= self._waypoint_idx < len(self._waypoints):
            return float(self._waypoints[self._waypoint_idx].get("scan_duration_s", self._spin_duration))
        return self._spin_duration

    def _publish_cmd(self, angular, linear):
        twist = Twist()
        twist.angular.z = float(angular)
        twist.linear.x = float(linear)
        self._cmd_pub.publish(twist)

    def _publish_search_markers(self):
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        line = Marker()
        line.header.frame_id = "map"
        line.header.stamp = stamp
        line.ns = "tire_search_path"
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.05
        line.color.a = 0.9
        line.color.r = 0.1
        line.color.g = 0.45
        line.color.b = 1.0

        for idx, wp in enumerate(self._waypoints):
            x = float(wp["x"])
            y = float(wp["y"])
            line.points.append(Point(x=x, y=y, z=0.05))

            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = stamp
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.08
            yaw = float(wp.get("yaw", 0.0))
            pose.pose.orientation.z = math.sin(yaw * 0.5)
            pose.pose.orientation.w = math.cos(yaw * 0.5)

            marker = Marker()
            marker.header = pose.header
            marker.ns = "tire_search_waypoints"
            marker.id = idx
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.pose = pose.pose
            marker.scale.x = 0.55
            marker.scale.y = 0.10
            marker.scale.z = 0.10
            marker.color.a = 0.95
            if idx < self._waypoint_idx:
                marker.color.r = 0.55
                marker.color.g = 0.55
                marker.color.b = 0.55
            elif idx == self._waypoint_idx:
                marker.color.r = 1.0
                marker.color.g = 0.75
                marker.color.b = 0.1
            else:
                marker.color.r = 0.1
                marker.color.g = 0.45
                marker.color.b = 1.0
            markers.markers.append(marker)

            text = Marker()
            text.header.frame_id = "map"
            text.header.stamp = stamp
            text.ns = "tire_search_labels"
            text.id = idx
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = x
            text.pose.position.y = y
            text.pose.position.z = 0.55
            text.scale.z = 0.28
            text.color.a = 0.95
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.text = str(wp.get("id", f"wp_{idx}"))
            markers.markers.append(text)

        markers.markers.append(line)
        self._marker_pub.publish(markers)


def main():
    rclpy.init()
    node = TireSearchScanNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
