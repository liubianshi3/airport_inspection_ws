import csv
import json
import os
import shutil
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np


EXPERIMENT_RESULT_FIELDS = [
    "run_id",
    "scene_name",
    "method_name",
    "detector_mode",
    "pose_mode",
    "start_time",
    "end_time",
    "total_time",
    "world_file",
    "map_file",
    "random_seed",
    "total_inspection_items",
    "passed_items_before_reacquisition",
    "passed_items_after_reacquisition",
    "evidence_coverage_before",
    "evidence_coverage_after",
    "mean_quality_before",
    "mean_quality_after",
    "num_reacquisition",
    "reacquisition_success_rate",
    "recovery_rate",
    "navigation_success_rate",
    "travel_distance",
    "inspection_time",
    "report_complete",
]

EVIDENCE_DETAIL_FIELDS = [
    "run_id",
    "scene_name",
    "method_name",
    "detector_mode",
    "pose_mode",
    "object_id",
    "object_class",
    "inspection_item",
    "goal_id",
    "image_path",
    "debug_image_path",
    "is_reacquisition",
    "q_total",
    "visibility_score",
    "scale_score",
    "completeness_score",
    "sharpness_score",
    "exposure_score",
    "angle_score",
    "passed",
    "failure_reason",
    "before_or_after",
    "timestamp",
]

DETECTION_RESULT_FIELDS = [
    "run_id",
    "timestamp",
    "image_path",
    "debug_image_path",
    "object_id",
    "object_class",
    "detector_mode",
    "bbox_x",
    "bbox_y",
    "bbox_w",
    "bbox_h",
    "confidence",
    "pose_source",
    "estimated_x",
    "estimated_y",
    "estimated_z",
    "truth_x",
    "truth_y",
    "truth_z",
    "pose_error",
    "detection_success",
    "failure_reason",
]

NAV_RESULT_FIELDS = [
    "run_id",
    "goal_id",
    "goal_type",
    "target_x",
    "target_y",
    "target_yaw",
    "arrived_x",
    "arrived_y",
    "arrived_yaw",
    "position_error",
    "yaw_error",
    "navigation_success",
    "navigation_time",
    "path_length",
    "failure_reason",
    "timestamp",
]

REACQUISITION_RESULT_FIELDS = [
    "run_id",
    "object_id",
    "object_class",
    "inspection_item",
    "failure_reason",
    "old_score",
    "new_score",
    "score_gain",
    "reacquisition_goal_x",
    "reacquisition_goal_y",
    "reacquisition_goal_yaw",
    "reacquisition_success",
    "num_attempts",
    "motion_cost",
    "expected_gain",
    "actual_gain",
    "timestamp",
]

VIEWPOINT_CANDIDATE_FIELDS = [
    "run_id",
    "reacq_id",
    "candidate_id",
    "object_id",
    "inspection_item",
    "candidate_x",
    "candidate_y",
    "candidate_yaw",
    "expected_gain",
    "motion_cost",
    "collision_risk",
    "view_invalid_penalty",
    "total_score",
    "selected",
    "filtered_reason",
]

QUALITY_BREAKDOWN_FIELDS = [
    "run_id",
    "object_id",
    "inspection_item",
    "image_path",
    "visibility_score",
    "scale_score",
    "completeness_score",
    "sharpness_score",
    "exposure_score",
    "angle_score",
    "q_total",
    "passed",
]

ANCHOR_GATE_RESULT_FIELDS = [
    "run_id", "timestamp", "anchor_id", "class_name",
    "raw_x", "raw_y", "raw_z",
    "prior_x", "prior_y", "prior_z",
    "prior_error_m", "raw_confidence",
    "decision", "source",
]

SYSTEM_STATUS_FIELDS = [
    "timestamp",
    "state",
    "current_goal_id",
    "current_object_id",
    "current_action",
    "message",
    "error_code",
]


class ExperimentLogger:
    def __init__(self, run_id, workspace_root=None, allow_existing=False):
        self.workspace_root = Path(workspace_root) if workspace_root else find_workspace_root()
        self.experiment_root = self.workspace_root / "experiment_data"
        self.all_results_dir = self.experiment_root / "all_results"
        self.run_id = str(run_id or make_default_run_id())
        self.run_dir = self.create_run_dir(self.run_id, allow_existing=allow_existing)
        self.start_time = now_iso()

        self.images_dir = self.run_dir / "images"
        self.metrics_dir = self.run_dir / "metrics"
        self.reports_dir = self.run_dir / "reports"
        self.figures_dir = self.run_dir / "figures"
        self.config_snapshot_dir = self.run_dir / "config_snapshot"
        self.rosbag_dir = self.run_dir / "rosbag"
        self._ensure_layout()
        self._ensure_metric_files()
        self.write_readme(
            "Experiment run directory created. Some artifacts may remain empty until "
            "the experiment reaches the corresponding stage."
        )

    def create_run_dir(self, run_id, allow_existing=False):
        self.experiment_root.mkdir(parents=True, exist_ok=True)
        self.all_results_dir.mkdir(parents=True, exist_ok=True)
        run_dir = self.experiment_root / str(run_id)
        if run_dir.exists() and not allow_existing:
            base = str(run_id)
            idx = 1
            while True:
                candidate = self.experiment_root / f"{base}_{idx:03d}"
                if not candidate.exists():
                    run_dir = candidate
                    self.run_id = run_dir.name
                    break
                idx += 1
        run_dir.mkdir(parents=True, exist_ok=allow_existing)
        return run_dir

    def save_config_snapshot(self, config_paths):
        self.config_snapshot_dir.mkdir(parents=True, exist_ok=True)
        for path in config_paths:
            if not path:
                continue
            src = Path(path).expanduser()
            if src.exists() and src.is_file():
                shutil.copy2(src, self.config_snapshot_dir / src.name)

    def log_system_status(
        self,
        state,
        current_goal_id="",
        current_object_id="",
        current_action="",
        message="",
        error_code="",
        timestamp=None,
    ):
        self._append_csv(
            self.metrics_dir / "system_status.csv",
            SYSTEM_STATUS_FIELDS,
            {
                "timestamp": timestamp or now_iso(),
                "state": state,
                "current_goal_id": current_goal_id,
                "current_object_id": current_object_id,
                "current_action": current_action,
                "message": message,
                "error_code": error_code,
            },
        )

    def log_navigation_result(self, **kwargs):
        row = {field: kwargs.get(field, "") for field in NAV_RESULT_FIELDS}
        row["run_id"] = row["run_id"] or self.run_id
        row["timestamp"] = row["timestamp"] or now_iso()
        self._append_csv(self.metrics_dir / "nav_result.csv", NAV_RESULT_FIELDS, row)

    def log_evidence_detail(self, **kwargs):
        row = {field: kwargs.get(field, "") for field in EVIDENCE_DETAIL_FIELDS}
        row["run_id"] = row["run_id"] or self.run_id
        row["timestamp"] = row["timestamp"] or now_iso()
        self._append_csv(self.metrics_dir / "evidence_detail.csv", EVIDENCE_DETAIL_FIELDS, row)

    def log_detection_result(self, **kwargs):
        row = {field: kwargs.get(field, "") for field in DETECTION_RESULT_FIELDS}
        row["run_id"] = row["run_id"] or self.run_id
        row["timestamp"] = row["timestamp"] or now_iso()
        self._append_csv(self.metrics_dir / "detection_result.csv", DETECTION_RESULT_FIELDS, row)

    def log_reacquisition_result(self, **kwargs):
        row = {field: kwargs.get(field, "") for field in REACQUISITION_RESULT_FIELDS}
        row["run_id"] = row["run_id"] or self.run_id
        row["timestamp"] = row["timestamp"] or now_iso()
        self._append_csv(self.metrics_dir / "reacquisition_result.csv", REACQUISITION_RESULT_FIELDS, row)

    def log_viewpoint_candidate(self, **kwargs):
        row = {field: kwargs.get(field, "") for field in VIEWPOINT_CANDIDATE_FIELDS}
        row["run_id"] = row["run_id"] or self.run_id
        self._append_csv(self.metrics_dir / "viewpoint_candidates.csv", VIEWPOINT_CANDIDATE_FIELDS, row)

    def log_quality_breakdown(self, **kwargs):
        row = {field: kwargs.get(field, "") for field in QUALITY_BREAKDOWN_FIELDS}
        row["run_id"] = row["run_id"] or self.run_id
        self._append_csv(self.metrics_dir / "quality_breakdown.csv", QUALITY_BREAKDOWN_FIELDS, row)

    def save_image(
        self,
        image,
        goal_id,
        object_class,
        inspection_item,
        before_or_after,
        image_type="raw",
        timestamp=None,
        bbox=None,
        score=None,
    ):
        timestamp = timestamp or file_timestamp()
        safe_name = "_".join([
            timestamp,
            sanitize(goal_id),
            sanitize(object_class),
            sanitize(inspection_item),
            sanitize(before_or_after),
        ])
        subdir = self.images_dir / image_type
        subdir.mkdir(parents=True, exist_ok=True)
        path = subdir / f"{safe_name}.png"
        frame = np.zeros((480, 640, 3), dtype=np.uint8) if image is None else image.copy()
        if image_type == "debug_bbox" and bbox:
            x, y, w, h = [int(v) for v in bbox]
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 255), 2)
            label = f"{inspection_item}"
            if score is not None:
                label += f" Q={float(score):.2f}"
            cv2.putText(frame, label, (max(0, x), max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        cv2.imwrite(str(path), frame)
        return str(path)

    def generate_experiment_summary(
        self,
        scene_name,
        method_name,
        world_file="",
        map_file="",
        random_seed="",
        detector_mode="v2_color_detection",
        pose_mode="gazebo_truth_assisted",
        total_time=None,
        travel_distance="",
        inspection_time=None,
        report_complete=True,
    ):
        evidence = self.read_csv(self.metrics_dir / "evidence_detail.csv")
        nav = self.read_csv(self.metrics_dir / "nav_result.csv")
        reacq = self.read_csv(self.metrics_dir / "reacquisition_result.csv")
        before_rows = [r for r in evidence if r.get("before_or_after") != "after"]
        final_by_item = {}
        for row in evidence:
            key = (row.get("object_id", ""), row.get("inspection_item", ""))
            final_by_item[key] = row
        total_items = len(final_by_item)
        passed_before = count_passed_latest(before_rows)
        passed_after = sum(1 for row in final_by_item.values() if truthy(row.get("passed")))
        mean_before = mean_float([r.get("q_total") for r in latest_by_item(before_rows).values()])
        mean_after = mean_float([r.get("q_total") for r in final_by_item.values()])
        nav_success = [truthy(r.get("navigation_success")) for r in nav]
        nav_rate = sum(1 for ok in nav_success if ok) / float(len(nav_success) or 1)
        reacq_success = [truthy(r.get("reacquisition_success")) for r in reacq]
        reacq_success_rate = sum(1 for ok in reacq_success if ok) / float(len(reacq_success) or 1)
        recovered = 0
        for row in reacq:
            if float_or_zero(row.get("old_score")) < 0.75 and float_or_zero(row.get("new_score")) >= 0.75:
                recovered += 1
        recovery_rate = recovered / float(len(reacq) or 1)
        end_time = now_iso()
        summary = {
            "run_id": self.run_id,
            "scene_name": scene_name,
            "method_name": method_name,
            "detector_mode": detector_mode,
            "pose_mode": pose_mode,
            "start_time": self.start_time,
            "end_time": end_time,
            "total_time": total_time if total_time is not None else "",
            "world_file": world_file,
            "map_file": map_file,
            "random_seed": random_seed,
            "total_inspection_items": total_items,
            "passed_items_before_reacquisition": passed_before,
            "passed_items_after_reacquisition": passed_after,
            "evidence_coverage_before": passed_before / float(total_items or 1),
            "evidence_coverage_after": passed_after / float(total_items or 1),
            "mean_quality_before": mean_before,
            "mean_quality_after": mean_after,
            "num_reacquisition": len(reacq),
            "reacquisition_success_rate": reacq_success_rate,
            "recovery_rate": recovery_rate,
            "navigation_success_rate": nav_rate,
            "travel_distance": travel_distance,
            "inspection_time": inspection_time if inspection_time is not None else total_time,
            "report_complete": bool(report_complete),
        }
        self._write_csv(self.metrics_dir / "experiment_result.csv", EXPERIMENT_RESULT_FIELDS, [summary])
        self._write_report_json(summary, evidence, reacq)
        self._write_report_csv(evidence)
        self.generate_markdown_report(summary, evidence, reacq)
        self.generate_figures(evidence, nav, reacq)
        return summary

    def generate_markdown_report(self, summary, evidence_rows=None, reacq_rows=None):
        evidence_rows = evidence_rows if evidence_rows is not None else self.read_csv(self.metrics_dir / "evidence_detail.csv")
        reacq_rows = reacq_rows if reacq_rows is not None else self.read_csv(self.metrics_dir / "reacquisition_result.csv")
        failed = [r for r in latest_by_item(evidence_rows).values() if not truthy(r.get("passed"))]
        key_images = [r.get("image_path", "") for r in evidence_rows if r.get("image_path")]
        md = [
            f"# Inspection Report {self.run_id}",
            "",
            f"1. Run ID: {self.run_id}",
            f"2. Scene name: {summary.get('scene_name', '')}",
            f"3. Method name: {summary.get('method_name', '')}",
            f"4. Total inspection items: {summary.get('total_inspection_items', '')}",
            f"5. Passed before reacquisition: {summary.get('passed_items_before_reacquisition', '')}",
            f"6. Passed after reacquisition: {summary.get('passed_items_after_reacquisition', '')}",
            f"7. Evidence coverage after: {float(summary.get('evidence_coverage_after') or 0.0):.3f}",
            f"8. Mean quality after: {float(summary.get('mean_quality_after') or 0.0):.3f}",
            f"9. Reacquisition count: {summary.get('num_reacquisition', '')}",
            "",
            "## Failed Items",
        ]
        if failed:
            for row in failed:
                md.append(f"- {row.get('object_id')} / {row.get('inspection_item')}: {row.get('failure_reason')}")
        else:
            md.append("- None")
        md += ["", "## Reacquisition Score Changes"]
        if reacq_rows:
            for row in reacq_rows:
                md.append(
                    f"- {row.get('object_id')} / {row.get('inspection_item')}: "
                    f"{row.get('old_score')} -> {row.get('new_score')} "
                    f"(gain {row.get('score_gain')})"
                )
        else:
            md.append("- None")
        md += ["", "## Key Images"]
        for path in key_images[:20]:
            md.append(f"- {path}")
        if not key_images:
            md.append("- None")
        (self.reports_dir / "inspection_report.md").write_text("\n".join(md), encoding="utf-8")

    def generate_figures(self, evidence_rows=None, nav_rows=None, reacq_rows=None):
        evidence_rows = evidence_rows if evidence_rows is not None else self.read_csv(self.metrics_dir / "evidence_detail.csv")
        nav_rows = nav_rows if nav_rows is not None else self.read_csv(self.metrics_dir / "nav_result.csv")
        reacq_rows = reacq_rows if reacq_rows is not None else self.read_csv(self.metrics_dir / "reacquisition_result.csv")
        self._bar_chart(
            self.figures_dir / "evidence_score_bar.png",
            [f"{r.get('object_id')}:{r.get('inspection_item')}" for r in evidence_rows],
            [float_or_zero(r.get("q_total")) for r in evidence_rows],
            "Evidence Q",
        )
        before = count_passed_latest([r for r in evidence_rows if r.get("before_or_after") != "after"])
        after = sum(1 for r in latest_by_item(evidence_rows).values() if truthy(r.get("passed")))
        self._bar_chart(self.figures_dir / "before_after_reacquisition.png", ["before", "after"], [before, after], "Passed items")
        self._points_plot(self.figures_dir / "inspection_points.png", nav_rows, target=True)
        self._points_plot(self.figures_dir / "trajectory.png", nav_rows, target=False)
        self._write_all_results_placeholders()

    def write_readme(self, note):
        text = [
            f"# Experiment Run {self.run_id}",
            "",
            f"- Workspace root: {self.workspace_root}",
            f"- Run directory: {self.run_dir}",
            f"- Created at: {self.start_time}",
            "",
            "## Notes",
            "",
            note,
            "",
            "Expected directories are created even if a stage has not produced artifacts yet.",
        ]
        (self.run_dir / "README.md").write_text("\n".join(text), encoding="utf-8")

    def read_csv(self, path):
        path = Path(path)
        if not path.exists():
            return []
        with path.open(newline="") as f:
            return list(csv.DictReader(f))

    def _ensure_layout(self):
        for directory in [
            self.images_dir / "raw",
            self.images_dir / "debug_bbox",
            self.images_dir / "before_reacquisition",
            self.images_dir / "after_reacquisition",
            self.images_dir / "failure_cases",
            self.metrics_dir,
            self.reports_dir,
            self.figures_dir,
            self.config_snapshot_dir,
            self.rosbag_dir,
        ]:
            directory.mkdir(parents=True, exist_ok=True)
        (self.rosbag_dir / "run.bag").touch(exist_ok=True)

    def _ensure_metric_files(self):
        files = {
            "experiment_result.csv": EXPERIMENT_RESULT_FIELDS,
            "evidence_detail.csv": EVIDENCE_DETAIL_FIELDS,
            "detection_result.csv": DETECTION_RESULT_FIELDS,
            "nav_result.csv": NAV_RESULT_FIELDS,
            "reacquisition_result.csv": REACQUISITION_RESULT_FIELDS,
            "viewpoint_candidates.csv": VIEWPOINT_CANDIDATE_FIELDS,
            "quality_breakdown.csv": QUALITY_BREAKDOWN_FIELDS,
            "system_status.csv": SYSTEM_STATUS_FIELDS,
            "anchor_gate_result.csv": ANCHOR_GATE_RESULT_FIELDS,
        }
        for name, fields in files.items():
            path = self.metrics_dir / name
            if not path.exists():
                self._write_csv(path, fields, [])

    def _append_csv(self, path, fieldnames, row):
        exists = Path(path).exists()
        with Path(path).open("a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            if not exists:
                writer.writeheader()
            writer.writerow(row)

    def _write_csv(self, path, fieldnames, rows):
        with Path(path).open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for row in rows:
                writer.writerow({field: row.get(field, "") for field in fieldnames})

    def _write_report_json(self, summary, evidence_rows, reacq_rows):
        payload = {
            "summary": summary,
            "failed_items": [r for r in latest_by_item(evidence_rows).values() if not truthy(r.get("passed"))],
            "reacquisition": reacq_rows,
            "key_images": [r.get("image_path", "") for r in evidence_rows if r.get("image_path")],
        }
        (self.reports_dir / "inspection_report.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")

    def _write_report_csv(self, evidence_rows):
        self._write_csv(self.reports_dir / "inspection_report.csv", EVIDENCE_DETAIL_FIELDS, evidence_rows)

    def _bar_chart(self, path, labels, values, title):
        width, height = 960, 540
        image = np.full((height, width, 3), 255, dtype=np.uint8)
        cv2.putText(image, title, (30, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (20, 20, 20), 2)
        if not values:
            cv2.putText(image, "No data", (30, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (80, 80, 80), 2)
            cv2.imwrite(str(path), image)
            return
        max_value = max(max(values), 1.0)
        left, bottom = 70, height - 80
        chart_h, chart_w = height - 150, width - 120
        bar_w = max(8, int(chart_w / max(len(values), 1) * 0.65))
        step = chart_w / max(len(values), 1)
        cv2.line(image, (left, bottom), (left + chart_w, bottom), (0, 0, 0), 2)
        cv2.line(image, (left, bottom), (left, bottom - chart_h), (0, 0, 0), 2)
        for idx, value in enumerate(values):
            x = int(left + idx * step + step * 0.2)
            h = int(chart_h * float(value) / max_value)
            cv2.rectangle(image, (x, bottom - h), (x + bar_w, bottom), (60, 130, 220), -1)
            cv2.putText(image, f"{float(value):.2f}", (x, max(70, bottom - h - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 1)
        cv2.imwrite(str(path), image)

    def _points_plot(self, path, nav_rows, target=True):
        width, height = 720, 540
        image = np.full((height, width, 3), 255, dtype=np.uint8)
        title = "Inspection Points" if target else "Trajectory"
        cv2.putText(image, title, (30, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (20, 20, 20), 2)
        xs = []
        ys = []
        for row in nav_rows:
            x_key = "target_x" if target else "arrived_x"
            y_key = "target_y" if target else "arrived_y"
            if row.get(x_key) != "" and row.get(y_key) != "":
                xs.append(float_or_zero(row.get(x_key)))
                ys.append(float_or_zero(row.get(y_key)))
        if not xs:
            cv2.putText(image, "No navigation data", (30, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (80, 80, 80), 2)
            cv2.imwrite(str(path), image)
            return
        min_x, max_x = min(xs) - 0.5, max(xs) + 0.5
        min_y, max_y = min(ys) - 0.5, max(ys) + 0.5
        prev = None
        for x, y in zip(xs, ys):
            px = int(80 + (x - min_x) / max(max_x - min_x, 1e-6) * 560)
            py = int(460 - (y - min_y) / max(max_y - min_y, 1e-6) * 360)
            cv2.circle(image, (px, py), 7, (40, 170, 80), -1)
            if prev is not None:
                cv2.line(image, prev, (px, py), (80, 80, 80), 2)
            prev = (px, py)
        cv2.imwrite(str(path), image)

    def _write_all_results_placeholders(self):
        for name in [
            "ecr_comparison.png",
            "mean_quality_comparison.png",
            "reacquisition_count_comparison.png",
            "inspection_time_comparison.png",
            "quality_gain_comparison.png",
        ]:
            path = self.all_results_dir / name
            if not path.exists():
                image = np.full((640, 960, 3), 255, dtype=np.uint8)
                cv2.putText(image, name, (40, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (20, 20, 20), 2)
                cv2.putText(image, "Aggregate figure placeholder", (40, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (80, 80, 80), 2)
                cv2.imwrite(str(path), image)


def find_workspace_root(start_path=None):
    env_root = os.environ.get("AIRPORT_INSPECTION_WS")
    if env_root:
        return Path(env_root).expanduser().resolve()
    current = Path(start_path or __file__).resolve()
    for candidate in [current] + list(current.parents):
        if (candidate / "src").exists() and (candidate / "build").exists() and (candidate / "install").exists():
            return candidate
    cwd = Path.cwd().resolve()
    print(f"WARNING: airport workspace root not found; using current working directory: {cwd}")
    return cwd


def make_default_run_id():
    return "run_" + datetime.now().strftime("%Y%m%d_%H%M%S")


def now_iso():
    return datetime.now().isoformat(timespec="seconds")


def file_timestamp():
    return datetime.now().strftime("%Y-%m-%d_%H-%M-%S")


def sanitize(value):
    text = str(value or "none")
    return "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in text)


def truthy(value):
    return str(value).strip().lower() in ("1", "true", "yes", "y")


def float_or_zero(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return 0.0


def mean_float(values):
    clean = [float_or_zero(v) for v in values]
    return sum(clean) / float(len(clean) or 1)


def latest_by_item(rows):
    latest = {}
    for row in rows:
        latest[(row.get("object_id", ""), row.get("inspection_item", ""))] = row
    return latest


def count_passed_latest(rows):
    return sum(1 for row in latest_by_item(rows).values() if truthy(row.get("passed")))
