import math
from pathlib import Path

import rclpy
import yaml
from airport_inspection_msgs.msg import InspectionGoal, InspectionGoalArray, SemanticAnchorArray
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


def pose_yaw(pose):
    q = pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class InitialViewpointGenerator(Node):
    def __init__(self):
        super().__init__("initial_viewpoint_generator")
        self.declare_parameter("viewpoint_templates", "")
        self.declare_parameter("anchor_topic", "/semantic_anchors")
        self.templates = self._load_templates(self.get_parameter("viewpoint_templates").value)
        goals_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goals_pub = self.create_publisher(InspectionGoalArray, "/initial_inspection_goals", goals_qos)
        self.marker_pub = self.create_publisher(MarkerArray, "/inspection_goal_markers", 10)
        anchor_topic = self.get_parameter("anchor_topic").value
        self.create_subscription(SemanticAnchorArray, anchor_topic, self._anchors_cb, 10)

    def _load_templates(self, path):
        if not path:
            raise RuntimeError("viewpoint_templates parameter is required")
        return yaml.safe_load(Path(path).read_text()) or {}

    def _anchors_cb(self, msg):
        if not msg.anchors:
            return
        yaw = self._inspection_yaw(msg.anchors)
        goals = InspectionGoalArray()
        goals.header = msg.header
        markers = MarkerArray()
        marker_id = 0

        for anchor in msg.anchors:
            cfg = self.templates.get(anchor.class_name, {})
            for vp in cfg.get("viewpoints", []):
                dx = float(vp.get("dx", 0.0))
                dy = float(vp.get("dy", 0.0))
                gx = anchor.pose_map.position.x + math.cos(yaw) * dx - math.sin(yaw) * dy
                gy = anchor.pose_map.position.y + math.sin(yaw) * dx + math.cos(yaw) * dy
                goal_yaw = math.atan2(anchor.pose_map.position.y - gy, anchor.pose_map.position.x - gx)

                pose = PoseStamped()
                pose.header = msg.header
                pose.pose.position.x = gx
                pose.pose.position.y = gy
                pose.pose.position.z = 0.0
                q = yaw_to_quaternion(goal_yaw)
                pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q

                goal = InspectionGoal()
                goal.header = msg.header
                goal.goal_id = f"{anchor.anchor_id}_{vp.get('name', 'view')}"
                goal.object_id = anchor.anchor_id
                goal.object_class = anchor.class_name
                goal.viewpoint_name = str(vp.get("name", "view"))
                goal.pose = pose
                goal.expected_items = [str(x) for x in vp.get("expected_items", [])]
                goal.expected_distance = float(math.hypot(anchor.pose_map.position.x - gx, anchor.pose_map.position.y - gy))
                goal.expected_angle = float(goal_yaw)
                goal.priority = self._priority(anchor.class_name)
                goals.goals.append(goal)

                marker = Marker()
                marker.header = msg.header
                marker.ns = "inspection_goals"
                marker.id = marker_id
                marker.type = Marker.ARROW
                marker.action = Marker.ADD
                marker.pose = pose.pose
                marker.scale.x = 0.35
                marker.scale.y = 0.06
                marker.scale.z = 0.06
                marker.color.a = 0.9
                marker.color.r = 0.1
                marker.color.g = 0.9
                marker.color.b = 0.2
                markers.markers.append(marker)
                marker_id += 1

        goals.goals.sort(key=self._goal_sort_key)
        self.goals_pub.publish(goals)
        self.marker_pub.publish(markers)
        self.get_logger().info(f"Published {len(goals.goals)} initial inspection goals", throttle_duration_sec=5.0)

    def _inspection_yaw(self, anchors):
        ground = [a for a in anchors if a.class_name == "ground_line"]
        if ground:
            return pose_yaw(ground[0].pose_map)
        tires = [a for a in anchors if a.class_name == "tire"]
        chocks = [a for a in anchors if a.class_name == "wheel_chock"]
        if tires and chocks:
            dx = chocks[0].pose_map.position.x - tires[0].pose_map.position.x
            dy = chocks[0].pose_map.position.y - tires[0].pose_map.position.y
            if abs(dx) + abs(dy) > 1e-3:
                return math.atan2(dy, dx)
        return 0.0

    def _priority(self, class_name):
        return {"tire": 1, "wheel_chock": 1, "landing_gear": 2, "ground_line": 3, "global": 4}.get(class_name, 9)

    def _goal_sort_key(self, goal):
        name = goal.viewpoint_name
        if "front" in name:
            view_order = 0
        elif "side" in name:
            view_order = 1
        else:
            view_order = 2
        return (
            view_order,
            round(float(goal.pose.pose.position.x), 3),
            round(abs(float(goal.pose.pose.position.y)), 3),
            int(goal.priority),
            goal.goal_id,
        )


def main():
    rclpy.init()
    node = InitialViewpointGenerator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
