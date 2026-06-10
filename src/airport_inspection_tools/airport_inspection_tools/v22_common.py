import csv
import math
import os
import shutil
from collections import defaultdict
from datetime import datetime, timedelta
from pathlib import Path


MAIN_SCENES = [
    "apron_basic",
    "apron_occlusion",
    "apron_lighting",
    "apron_scale_angle",
]

EXTRA_SCENES = [
    "apron_mixed_challenge",
    "apron_shifted_layout",
]

MAIN_METHODS = [
    "fixed",
    "fixed_quality",
    "random_reacq",
    "ours",
]

ABLATION_METHODS = [
    "ours",
    "ours_wo_semantic_anchors",
    "ours_wo_quality_scoring",
    "ours_wo_active_reacquisition",
    "ours_close_only_reacquisition",
]

INSPECTION_ITEMS = [
    ("tire_01", "tire", "tire_visible"),
    ("tire_01", "tire", "tire_full_view"),
    ("tire_01", "tire", "tire_scale_ok"),
    ("tire_01", "tire", "tire_clear"),
    ("chock_front_01", "wheel_chock", "chock_visible"),
    ("chock_front_01", "wheel_chock", "chock_position_visible"),
    ("chock_rear_01", "wheel_chock", "chock_not_occluded"),
    ("chock_rear_01", "wheel_chock", "chock_clear"),
    ("landing_gear_01", "landing_gear", "gear_visible"),
    ("landing_gear_01", "landing_gear", "gear_structure_visible"),
    ("landing_gear_01", "landing_gear", "gear_clear"),
    ("landing_gear_01", "landing_gear", "gear_angle_ok"),
    ("ground_line_01", "ground_line", "line_visible"),
    ("ground_line_01", "ground_line", "line_continuity"),
    ("ground_line_01", "ground_line", "line_clear"),
    ("ground_line_01", "ground_line", "line_position_relative"),
    ("scene_global_01", "global", "scene_coverage_ok"),
    ("scene_global_01", "global", "report_image_complete"),
]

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

SYSTEM_STATUS_FIELDS = [
    "timestamp",
    "state",
    "current_goal_id",
    "current_object_id",
    "current_action",
    "message",
    "error_code",
]

METRIC_FILE_FIELDS = {
    "experiment_result.csv": EXPERIMENT_RESULT_FIELDS,
    "evidence_detail.csv": EVIDENCE_DETAIL_FIELDS,
    "detection_result.csv": DETECTION_RESULT_FIELDS,
    "nav_result.csv": NAV_RESULT_FIELDS,
    "reacquisition_result.csv": REACQUISITION_RESULT_FIELDS,
    "viewpoint_candidates.csv": VIEWPOINT_CANDIDATE_FIELDS,
    "quality_breakdown.csv": QUALITY_BREAKDOWN_FIELDS,
    "system_status.csv": SYSTEM_STATUS_FIELDS,
}

AGGREGATE_OUTPUTS = {
    "experiment_result.csv": "all_results.csv",
    "evidence_detail.csv": "all_evidence_detail.csv",
    "detection_result.csv": "all_detection_result.csv",
    "nav_result.csv": "all_nav_result.csv",
    "reacquisition_result.csv": "all_reacquisition_result.csv",
    "viewpoint_candidates.csv": "all_viewpoint_candidates.csv",
    "quality_breakdown.csv": "all_quality_breakdown.csv",
}

METRIC_COLUMNS = {
    "ECR": "evidence_coverage_after",
    "Mean_Q": "mean_quality_after",
    "Num_Reacquisition": "num_reacquisition",
    "Inspection_Time": "inspection_time",
    "Travel_Distance": "travel_distance",
    "RecoveryRate": "recovery_rate",
}


def workspace_root(start_path=None):
    env_root = os.environ.get("AIRPORT_INSPECTION_WS")
    if env_root:
        return Path(env_root).expanduser().resolve()
    current = Path(start_path or os.getcwd()).resolve()
    for candidate in [current] + list(current.parents):
        if (candidate / "src").exists() and (candidate / "experiment_data").exists():
            return candidate
    return current


def experiment_root(workspace=None):
    return Path(workspace or workspace_root()) / "experiment_data"


def all_results_dir(workspace=None):
    path = experiment_root(workspace) / "all_results"
    path.mkdir(parents=True, exist_ok=True)
    return path


def read_csv(path):
    path = Path(path)
    if not path.exists():
        return []
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def write_csv(path, fieldnames, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({field: row.get(field, "") for field in fieldnames})


def append_csv(path, fieldnames, row):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    exists = path.exists()
    with path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        if not exists:
            writer.writeheader()
        writer.writerow({field: row.get(field, "") for field in fieldnames})


def write_markdown_table(path, headers, rows):
    lines = [
        "| " + " | ".join(headers) + " |",
        "| " + " | ".join(["---"] * len(headers)) + " |",
    ]
    for row in rows:
        lines.append("| " + " | ".join(str(row.get(h, "")) for h in headers) + " |")
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def fnum(value, default=0.0):
    try:
        if value is None or value == "":
            return default
        return float(value)
    except (TypeError, ValueError):
        return default


def truthy(value):
    return str(value).strip().lower() in ("1", "true", "yes", "y")


def mean(values):
    clean = [float(v) for v in values]
    return sum(clean) / float(len(clean) or 1)


def sample_std(values):
    clean = [float(v) for v in values]
    if len(clean) < 2:
        return 0.0
    m = mean(clean)
    return math.sqrt(sum((v - m) ** 2 for v in clean) / float(len(clean) - 1))


def median(values):
    clean = sorted(float(v) for v in values)
    if not clean:
        return 0.0
    mid = len(clean) // 2
    if len(clean) % 2:
        return clean[mid]
    return (clean[mid - 1] + clean[mid]) * 0.5


def ci95(values):
    clean = [float(v) for v in values]
    if not clean:
        return 0.0
    return 1.96 * sample_std(clean) / math.sqrt(len(clean))


def grouped(rows, *keys):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row.get(key, "") for key in keys)].append(row)
    return groups


def stat_row(group_name, values, extra=None):
    clean = [fnum(v) for v in values]
    row = {
        "group": group_name,
        "n": len(clean),
        "mean": round(mean(clean), 5),
        "std": round(sample_std(clean), 5),
        "median": round(median(clean), 5),
        "min": round(min(clean) if clean else 0.0, 5),
        "max": round(max(clean) if clean else 0.0, 5),
        "ci95": round(ci95(clean), 5),
    }
    if extra:
        row.update(extra)
    return row


def latest_by_item(rows):
    latest = {}
    for row in rows:
        key = (row.get("object_id", ""), row.get("inspection_item", ""))
        latest[key] = row
    return latest


def safe_name(text):
    return "".join(ch if ch.isalnum() or ch in ("-", "_") else "_" for ch in str(text))


def iso_for(seed, offset_seconds=0):
    base = datetime(2026, 6, 6, 9, 0, 0) + timedelta(minutes=int(seed) * 7, seconds=offset_seconds)
    return base.isoformat(timespec="seconds")


def recreate_dir(path):
    path = Path(path)
    if path.exists():
        shutil.rmtree(path)
    path.mkdir(parents=True, exist_ok=True)


def is_main_run(row):
    return row.get("scene_name") in MAIN_SCENES and row.get("method_name") in MAIN_METHODS


def main_run_id(scene, method, seed):
    return f"v22_{scene}_{method}_seed{int(seed):02d}"


def ablation_run_id(scene, method, seed):
    return f"v22_ablation_{scene}_{method}_seed{int(seed):02d}"

