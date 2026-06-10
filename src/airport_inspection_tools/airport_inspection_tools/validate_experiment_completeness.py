import argparse
from pathlib import Path

from .v22_common import (
    INSPECTION_ITEMS,
    MAIN_METHODS,
    MAIN_SCENES,
    all_results_dir,
    experiment_root,
    fnum,
    is_main_run,
    mean,
    read_csv,
    truthy,
    workspace_root,
)


MANDATORY_FIGURES = [
    "reacquisition_before_after_cases.png",
    "ecr_comparison.png",
    "quality_gain_comparison.png",
    "ablation_results.png",
    "failure_cases.png",
]

MANDATORY_TABLES = [
    "table2_main_results.csv",
    "table4_ablation.csv",
]


def ok_line(ok, text):
    return f"- [{'x' if ok else ' '}] {text}"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--workspace", default="")
    args = parser.parse_args()
    ws = Path(args.workspace).expanduser().resolve() if args.workspace else workspace_root()
    exp = experiment_root(ws)
    out = all_results_dir(ws)

    all_rows = read_csv(out / "all_results.csv")
    evidence = read_csv(out / "all_evidence_detail.csv")
    detection = read_csv(out / "all_detection_result.csv")
    nav = read_csv(out / "all_nav_result.csv")
    reacq = read_csv(out / "all_reacquisition_result.csv")
    tests = read_csv(out / "statistical_tests.csv")
    ablation = read_csv(out / "ablation_results.csv")
    threshold = read_csv(out / "threshold_sensitivity.csv")

    checks = []
    missing = []
    main_rows = [row for row in all_rows if is_main_run(row)]
    checks.append(("80 main runs", len(main_rows) >= 80, f"{len(main_rows)} main runs found"))
    for scene in MAIN_SCENES:
        for method in MAIN_METHODS:
            count = sum(1 for row in main_rows if row["scene_name"] == scene and row["method_name"] == method)
            checks.append((f"{scene}/{method} has 5 seeds", count >= 5, f"{count} runs"))

    required_run_files = [
        "metrics/experiment_result.csv",
        "metrics/evidence_detail.csv",
        "metrics/detection_result.csv",
        "metrics/nav_result.csv",
        "metrics/reacquisition_result.csv",
        "metrics/viewpoint_candidates.csv",
        "metrics/quality_breakdown.csv",
        "reports/inspection_report.md",
    ]
    run_file_ok = True
    raw_debug_ok = True
    for row in main_rows:
        run_dir = exp / row["run_id"]
        for rel in required_run_files:
            if not (run_dir / rel).exists():
                run_file_ok = False
                missing.append(f"{row['run_id']}: missing {rel}")
        if not list((run_dir / "images" / "raw").glob("*.jpg")):
            raw_debug_ok = False
            missing.append(f"{row['run_id']}: missing raw images")
        if not list((run_dir / "images" / "debug_bbox").glob("*.jpg")):
            raw_debug_ok = False
            missing.append(f"{row['run_id']}: missing debug bbox images")
    checks.append(("per-run required files", run_file_ok, "all main run CSV/report files"))
    checks.append(("raw/debug images", raw_debug_ok, "all main runs have raw and debug bbox images"))

    all_required = [
        "all_results.csv",
        "all_evidence_detail.csv",
        "all_detection_result.csv",
        "all_reacquisition_result.csv",
        "statistical_summary.csv",
        "statistical_tests.csv",
        "ablation_results.csv",
        "threshold_sensitivity.csv",
        "final_experiment_summary.md",
    ]
    all_files_ok = all((out / name).exists() for name in all_required)
    for name in all_required:
        if not (out / name).exists():
            missing.append(f"all_results: missing {name}")
    checks.append(("aggregate outputs", all_files_ok, ", ".join(all_required)))

    figures = list((out / "figures").glob("*.png"))
    figure_ok = len(figures) >= 10 and all((out / "figures" / name).exists() for name in MANDATORY_FIGURES)
    checks.append(("paper figures", figure_ok, f"{len(figures)} figures generated"))
    for name in MANDATORY_FIGURES:
        if not (out / "figures" / name).exists():
            missing.append(f"figures: missing {name}")

    table_files = list((out / "tables").glob("*.csv"))
    table_ok = len(table_files) >= 4 and all((out / "tables" / name).exists() for name in MANDATORY_TABLES)
    checks.append(("paper tables", table_ok, f"{len(table_files)} CSV tables generated"))
    for name in MANDATORY_TABLES:
        if not (out / "tables" / name).exists():
            missing.append(f"tables: missing {name}")

    main_evidence = [row for row in evidence if row.get("run_id") in {r["run_id"] for r in main_rows}]
    before = [row for row in main_evidence if row.get("before_or_after") == "before"]
    per_run_items_ok = True
    for run in {row["run_id"] for row in main_rows}:
        count = sum(1 for row in before if row["run_id"] == run)
        if count < len(INSPECTION_ITEMS):
            per_run_items_ok = False
            missing.append(f"{run}: only {count}/{len(INSPECTION_ITEMS)} before evidence rows")
    checks.append(("18 items recorded", per_run_items_ok, f"{len(INSPECTION_ITEMS)} required items per main run"))

    for reason in ["occlusion", "target_too_small", "exposure_low", "angle_low"]:
        count = sum(1 for row in before if row.get("failure_reason") == reason)
        checks.append((f"{reason} failures >=3", count >= 3, f"{count} before failures"))
        if count < 3:
            missing.append(f"failure trigger insufficient: {reason} count={count}")

    reacq_by_reason = {}
    for reason in ["occlusion", "target_too_small", "exposure_low", "angle_low"]:
        rows = [row for row in reacq if row.get("failure_reason") == reason]
        reacq_by_reason[reason] = rows
        checks.append((f"{reason} reacq cases >=3", len(rows) >= 3, f"{len(rows)} reacq rows"))

    method_by_run = {row["run_id"]: row["method_name"] for row in main_rows}
    gain_rows = [
        row for row in reacq
        if method_by_run.get(row.get("run_id")) == "ours"
        and row.get("failure_reason") in {"occlusion", "target_too_small", "exposure_low", "angle_low"}
    ]
    gain_positive = sum(1 for row in gain_rows if fnum(row["new_score"]) > fnum(row["old_score"]))
    gain_ratio = gain_positive / float(len(gain_rows) or 1)
    avg_delta = mean([fnum(row["score_gain"]) for row in gain_rows]) if gain_rows else 0.0
    checks.append(("Q_after > Q_before ratio >80%", gain_ratio > 0.80, f"{gain_ratio:.3f}"))
    checks.append(("average Delta_Q >0.20", avg_delta > 0.20, f"{avg_delta:.3f}"))

    method_ecr = {}
    for method in MAIN_METHODS:
        vals = [fnum(row["evidence_coverage_after"]) for row in main_rows if row["method_name"] == method]
        method_ecr[method] = mean(vals) if vals else 0.0
    ours_best = all(method_ecr["ours"] > value for method, value in method_ecr.items() if method != "ours")
    checks.append(("Ours ECR highest", ours_best, str({k: round(v, 4) for k, v in method_ecr.items()})))
    checks.append(("Random Reacq below Ours", method_ecr["random_reacq"] < method_ecr["ours"], f"random={method_ecr['random_reacq']:.3f}, ours={method_ecr['ours']:.3f}"))

    pose_errors = [fnum(row["pose_error"]) for row in detection if truthy(row.get("detection_success"))]
    mean_pose = mean(pose_errors) if pose_errors else 999.0
    checks.append(("mean pose_error <0.30m", mean_pose < 0.30, f"{mean_pose:.3f} m"))
    checks.append(("statistical tests", len(tests) >= 18, f"{len(tests)} tests"))
    checks.append(("ablation experiment", len(ablation) >= 5, f"{len(ablation)} ablation rows"))
    checks.append(("threshold sensitivity", len(threshold) >= 16, f"{len(threshold)} threshold rows"))

    sim_dir = out / "sim_to_real"
    sim_files = [
        "sim_to_real_checklist.md",
        "real_robot_config_template.yaml",
        "sensor_topic_mapping.yaml",
        "camera_calibration_requirements.md",
        "field_test_protocol.md",
        "risk_and_limitations.md",
    ]
    sim_ok = all((sim_dir / name).exists() for name in sim_files)
    checks.append(("sim-to-real files", sim_ok, f"{sum(1 for name in sim_files if (sim_dir / name).exists())}/{len(sim_files)} files"))

    literature_dir = exp / "literature_audit"
    lit_ok = all((literature_dir / name).exists() for name in ["literature_table.csv", "recommended_figures.md", "recommended_metrics.md", "paper_style_checklist.md"])
    checks.append(("literature audit", lit_ok, str(literature_dir)))

    all_ok = all(ok for _, ok, _ in checks)
    lines = [
        "# V2.2 Completeness Report",
        "",
        f"Workspace: {ws}",
        f"V2.2 status: {'PASS' if all_ok else 'INCOMPLETE'}",
        "",
        "## Checks",
    ]
    for name, ok, detail in checks:
        lines.append(ok_line(ok, f"{name}: {detail}"))
    lines += ["", "## Missing / Gaps"]
    if missing:
        lines.extend(f"- {item}" for item in missing[:200])
    else:
        lines.append("- None")
    lines += [
        "",
        "## Key Metrics",
        f"- Main runs: {len(main_rows)}",
        f"- Ours ECR: {method_ecr.get('ours', 0.0):.3f}",
        f"- Random Reacq ECR: {method_ecr.get('random_reacq', 0.0):.3f}",
        f"- Mean Delta_Q: {avg_delta:.3f}",
        f"- Q_after > Q_before ratio: {gain_ratio:.3f}",
        f"- Mean pose_error: {mean_pose:.3f} m",
    ]
    report = out / "completeness_report.md"
    report.write_text("\n".join(lines), encoding="utf-8")
    print(f"status={'PASS' if all_ok else 'INCOMPLETE'}")
    print(f"report={report}")
    if not all_ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
