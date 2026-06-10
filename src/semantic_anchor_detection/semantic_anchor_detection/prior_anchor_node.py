import math
from pathlib import Path

import rclpy
import yaml
from airport_inspection_msgs.msg import SemanticAnchor, SemanticAnchorArray
from geometry_msgs.msg import Pose
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quaternion(yaw):
    return [0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)]


class PriorAnchorNode(Node):
    def __init__(self):
        super().__init__("prior_anchor_node")
        self.declare_parameter("experiment_config", "")
        self.declare_parameter("publish_rate_hz", 5.0)

        exp_cfg = self.get_parameter("experiment_config").value
        self._objects = self._load_objects(exp_cfg)
        self._map_frame = "map"

        self._anchor_pub = self.create_publisher(
            SemanticAnchorArray, "/semantic_anchors", 10
        )
        self._marker_pub = self.create_publisher(
            MarkerArray, "/semantic_anchor_markers", 10
        )

        period = 1.0 / float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(period, self._publish)
        self.get_logger().info(
            f"Prior anchor node started: {len(self._objects)} objects from {exp_cfg}"
        )

    def _load_objects(self, path):
        if not path:
            raise RuntimeError("experiment_config parameter is required")
        data = yaml.safe_load(Path(path).read_text()) or {}
        return data.get("objects", [])

    def _pose_msg(self, obj):
        cfg = obj["pose"]
        p = Pose()
        p.position.x = float(cfg["x"])
        p.position.y = float(cfg["y"])
        p.position.z = float(cfg.get("z", 0.0))
        q = yaw_to_quaternion(float(cfg.get("yaw", 0.0)))
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
        return p

    def _publish(self):
        now = self.get_clock().now().to_msg()
        arr = SemanticAnchorArray()
        arr.header.stamp = now
        arr.header.frame_id = self._map_frame
        markers = MarkerArray()

        for idx, obj in enumerate(self._objects):
            anchor = SemanticAnchor()
            anchor.header = arr.header
            anchor.anchor_id = str(obj["anchor_id"])
            anchor.class_name = str(obj["class_name"])
            anchor.confidence = 1.0
            anchor.pose_map = self._pose_msg(obj)
            anchor.source = "prior"
            arr.anchors.append(anchor)

            marker = Marker()
            marker.header = arr.header
            marker.ns = "semantic_anchors"
            marker.id = idx
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose = anchor.pose_map
            marker.scale.x = 0.3
            marker.scale.y = 0.3
            marker.scale.z = 0.3
            marker.color.a = 0.7
            marker.color.r = 0.2
            marker.color.g = 0.5
            marker.color.b = 1.0
            markers.markers.append(marker)

            text = Marker()
            text.header = arr.header
            text.ns = "semantic_anchor_labels"
            text.id = 1000 + idx
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose = Pose()
            text.pose.position.x = anchor.pose_map.position.x
            text.pose.position.y = anchor.pose_map.position.y
            text.pose.position.z = anchor.pose_map.position.z + 0.6
            text.scale.z = 0.16
            text.color.a = 1.0
            text.color.r = 1.0
            text.color.g = 1.0
            text.color.b = 1.0
            text.text = f"{anchor.anchor_id}:{anchor.class_name}:{anchor.source}"
            markers.markers.append(text)

        self._anchor_pub.publish(arr)
        self._marker_pub.publish(markers)


def main():
    rclpy.init()
    node = PriorAnchorNode()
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
