import copy
import csv
import math
import os
from pathlib import Path

import rclpy
import yaml
from airport_inspection_msgs.msg import SemanticAnchorArray
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from tf2_ros.transform_exception import TransformException


ANCHOR_GATE_RESULT_FIELDS = [
    "run_id", "timestamp", "anchor_id", "class_name",
    "raw_x", "raw_y", "raw_z",
    "prior_x", "prior_y", "prior_z",
    "prior_error_m", "raw_confidence",
    "decision", "source",
]


class AnchorGateNode(Node):
    def __init__(self):
        super().__init__("anchor_gate_node")

        self.declare_parameter("input_topic", "/raw_semantic_anchors")
        self.declare_parameter("output_topic", "/filtered_semantic_anchors")
        self.declare_parameter("experiment_config", "")
        self.declare_parameter("mode", "prior_corrected_yolo")
        self.declare_parameter("target_class", "tire")
        self.declare_parameter("min_confidence", 0.25)
        self.declare_parameter("max_prior_error_warn_m", 1.5)
        self.declare_parameter("max_prior_error_reject_m", 6.0)
        self.declare_parameter("require_tf_ready", False)
        self.declare_parameter("require_localization_ready", False)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frames", ["base_link", "base_footprint"])
        self.declare_parameter("publish_rate_hz", 5.0)
        self.declare_parameter("run_id", "run_001")
        self.declare_parameter("metrics_dir", "")

        self._input_topic = self.get_parameter("input_topic").value
        self._output_topic = self.get_parameter("output_topic").value
        self._mode = self.get_parameter("mode").value
        self._exp_cfg_path = self.get_parameter("experiment_config").value
        self._target_class = self.get_parameter("target_class").value
        self._min_confidence = float(self.get_parameter("min_confidence").value)
        self._max_prior_error_warn_m = float(self.get_parameter("max_prior_error_warn_m").value)
        self._max_prior_error_reject_m = float(self.get_parameter("max_prior_error_reject_m").value)
        self._require_tf = bool(self.get_parameter("require_tf_ready").value)
        self._require_loc = bool(self.get_parameter("require_localization_ready").value)
        self._map_frame = self.get_parameter("map_frame").value
        self._base_frames = self.get_parameter("base_frames").value
        self._pub_rate = float(self.get_parameter("publish_rate_hz").value)
        self._run_id = self.get_parameter("run_id").value
        self._metrics_dir = self.get_parameter("metrics_dir").value

        self._priors_by_id = {}
        self._priors_by_class = {}
        self._parse_priors()
        if not self._priors_by_id and not self._priors_by_class:
            self.get_logger().warn(
                f"No priors loaded from {self._exp_cfg_path}, "
                "gate will reject all anchors"
            )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_subscription(
            SemanticAnchorArray, self._input_topic, self._anchor_cb, 10
        )

        self._filtered_pub = self.create_publisher(
            SemanticAnchorArray, self._output_topic, 10
        )
        self._diag_pub = self.create_publisher(
            String, "/anchor_gate/diagnostics", 10
        )

        self.create_timer(1.0 / max(self._pub_rate, 1.0), self._tick)
        self._last_diag = ""
        self._result_rows = []

        self.get_logger().info(
            f"Gate started: mode={self._mode}, target={self._target_class}, "
            f"min_conf={self._min_confidence}, "
            f"warn={self._max_prior_error_warn_m}m, reject={self._max_prior_error_reject_m}m, "
            f"priors_by_id={len(self._priors_by_id)}, "
            f"require_tf={self._require_tf}, require_loc={self._require_loc}"
        )

    def _parse_priors(self):
        if not self._exp_cfg_path or not os.path.exists(self._exp_cfg_path):
            return
        with open(self._exp_cfg_path) as f:
            cfg = yaml.safe_load(f)
        for obj in cfg.get("objects", []):
            anchor_id = obj.get("anchor_id", "")
            class_name = obj.get("class_name", "")
            pose = obj.get("pose", {})
            prior = {
                "anchor_id": anchor_id,
                "class_name": class_name,
                "x": float(pose.get("x", 0.0)),
                "y": float(pose.get("y", 0.0)),
                "z": float(pose.get("z", 0.0)),
            }
            if anchor_id:
                self._priors_by_id[anchor_id] = prior
            self._priors_by_class.setdefault(class_name, []).append(prior)

    def _tf_ready(self):
        for frame in self._base_frames:
            try:
                self._tf_buffer.lookup_transform(
                    self._map_frame, frame, rclpy.time.Time()
                )
                return True
            except TransformException:
                continue
        return False

    def _find_prior(self, anchor):
        anchor_id = anchor.anchor_id
        class_name = anchor.class_name

        if anchor_id and anchor_id in self._priors_by_id:
            return self._priors_by_id[anchor_id]

        priors = self._priors_by_class.get(class_name, [])
        if not priors:
            return None
        x = anchor.pose_map.position.x
        y = anchor.pose_map.position.y
        return min(priors, key=lambda p: math.hypot(p["x"] - x, p["y"] - y))

    def _anchor_cb(self, msg):
        if self._require_tf and not self._tf_ready():
            self.get_logger().debug("TF not ready, skipping anchors")
            return

        if self._require_loc and not self._tf_ready():
            self.get_logger().debug("Localization (TF) not ready, skipping anchors")
            return

        filtered = SemanticAnchorArray()
        filtered.header = msg.header
        decisions = []

        for anchor in msg.anchors:
            raw_x = anchor.pose_map.position.x
            raw_y = anchor.pose_map.position.y
            raw_z = anchor.pose_map.position.z
            class_name = anchor.class_name
            confidence = float(anchor.confidence)

            if class_name != self._target_class:
                self._log_result(anchor, None, 0.0, "REJECT_CLASS_MISMATCH", anchor.source)
                decisions.append("reject_class_mismatch")
                continue

            if confidence < self._min_confidence:
                self._log_result(anchor, None, 0.0, "REJECT_LOW_CONFIDENCE", anchor.source)
                decisions.append("reject_low_confidence")
                continue

            prior = self._find_prior(anchor)
            if prior is None:
                self._log_result(anchor, None, 0.0, "REJECT_NO_MATCHING_PRIOR", anchor.source)
                decisions.append("reject_no_prior")
                continue

            error = math.hypot(raw_x - prior["x"], raw_y - prior["y"])

            if self._mode == "prior_corrected_yolo":
                if error > self._max_prior_error_reject_m:
                    decision = "PRIOR_CORRECTED_LARGE_ERROR"
                    self.get_logger().warn(
                        f"Large error for {prior['anchor_id']}: "
                        f"raw=({raw_x:.2f},{raw_y:.2f}) "
                        f"err={error:.2f}m > reject={self._max_prior_error_reject_m}m, "
                        "but still correcting (demo mode)"
                    )
                elif error > self._max_prior_error_warn_m:
                    decision = "PRIOR_CORRECTED_WARN"
                    self.get_logger().info(
                        f"Notable error for {prior['anchor_id']}: "
                        f"err={error:.2f}m > warn={self._max_prior_error_warn_m}m"
                    )
                else:
                    decision = "PRIOR_CORRECTED"

                corrected_anchor = copy.deepcopy(anchor)
                corrected_anchor.pose_map.position.x = prior["x"]
                corrected_anchor.pose_map.position.y = prior["y"]
                corrected_anchor.pose_map.position.z = prior.get("z", raw_z)
                corrected_anchor.source = "prior_corrected_yolo"
                filtered.anchors.append(corrected_anchor)
                decisions.append(decision)
                self.get_logger().info(
                    f"{decision} {prior['anchor_id']}: "
                    f"raw=({raw_x:.2f},{raw_y:.2f}) "
                    f"err={error:.2f}m "
                    f"-> prior=({prior['x']:.2f},{prior['y']:.2f})",
                    throttle_duration_sec=3.0,
                )
                self._log_result(anchor, prior, error, decision, "prior_corrected_yolo")

            elif self._mode == "gated_yolo":
                if error <= self._max_prior_error_reject_m:
                    decision = "PASSED_GATE"
                    filtered.anchors.append(anchor)
                    self.get_logger().info(
                        f"Gate passed {prior['anchor_id']}: err={error:.2f}m"
                    )
                else:
                    decision = "REJECTED_LARGE_ERROR"
                    self.get_logger().warn(
                        f"Gate rejected {prior['anchor_id']}: "
                        f"err={error:.2f}m > {self._max_prior_error_reject_m}m"
                    )
                decisions.append(decision)
                self._log_result(anchor, prior, error, decision, anchor.source)

            else:
                decision = "PASS_UNKNOWN_MODE"
                filtered.anchors.append(anchor)
                decisions.append(decision)
                self._log_result(anchor, prior, error, decision, anchor.source)

        if filtered.anchors:
            self._filtered_pub.publish(filtered)

    def _log_result(self, anchor, prior, error, decision, source):
        row = {
            "run_id": self._run_id,
            "timestamp": str(self.get_clock().now().to_msg()),
            "anchor_id": anchor.anchor_id,
            "class_name": anchor.class_name,
            "raw_x": f"{anchor.pose_map.position.x:.4f}",
            "raw_y": f"{anchor.pose_map.position.y:.4f}",
            "raw_z": f"{anchor.pose_map.position.z:.4f}",
            "prior_x": f"{prior['x']:.4f}" if prior else "",
            "prior_y": f"{prior['y']:.4f}" if prior else "",
            "prior_z": f"{prior['z']:.4f}" if prior else "",
            "prior_error_m": f"{error:.4f}",
            "raw_confidence": f"{anchor.confidence:.4f}",
            "decision": decision,
            "source": source,
        }
        self._result_rows.append(row)
        self._flush_metrics()

    def _flush_metrics(self):
        if not self._metrics_dir:
            return
        metrics_path = Path(self._metrics_dir) / "anchor_gate_result.csv"
        metrics_path.parent.mkdir(parents=True, exist_ok=True)
        needs_header = not metrics_path.exists() or metrics_path.stat().st_size == 0
        with metrics_path.open("a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=ANCHOR_GATE_RESULT_FIELDS)
            if needs_header:
                writer.writeheader()
            for row in self._result_rows:
                writer.writerow(row)
        self._result_rows = []

    def _tick(self):
        tf_ok = self._tf_ready()
        diag = (
            f"anchor_gate: mode={self._mode}, "
            f"tf_ready={tf_ok}, "
            f"priors_by_id={len(self._priors_by_id)}, "
            f"priors_by_class={sum(len(v) for v in self._priors_by_class.values())}"
        )
        if diag != self._last_diag:
            self._last_diag = diag
            self._diag_pub.publish(String(data=diag))


def main():
    rclpy.init()
    node = AnchorGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._flush_metrics()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
