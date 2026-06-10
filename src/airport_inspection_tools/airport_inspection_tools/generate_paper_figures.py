import argparse
import shutil
from collections import defaultdict
from pathlib import Path

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from .v22_common import (
    ABLATION_METHODS,
    MAIN_METHODS,
    MAIN_SCENES,
    all_results_dir,
    fnum,
    grouped,
    read_csv,
    truthy,
    workspace_root,
)


METHOD_LABELS = {
    "fixed": "Fixed",
    "fixed_quality": "Fixed+Q",
    "random_reacq": "Random",
    "ours": "Ours",
    "ours_wo_semantic_anchors": "w/o anchors",
    "ours_wo_quality_scoring": "w/o Q",
    "ours_wo_active_reacquisition": "w/o active",
    "ours_close_only_reacquisition": "close-only",
}


def save_current(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    plt.tight_layout()
    plt.savefig(path, dpi=180)
    plt.close()


def copy_root(fig_path, out_dir):
    shutil.copy2(fig_path, out_dir / fig_path.name)


def mean_std(rows, column):
    values = [fnum(row.get(column)) for row in rows]
    if not values:
        return 0.0, 0.0
    mean = sum(values) / len(values)
    if len(values) == 1:
        return mean, 0.0
    var = sum((v - mean) ** 2 for v in values) / (len(values) - 1)
    return mean, var ** 0.5


def figure_pipeline(path):
    steps = ["Semantic\nanchors", "Local\nframe", "Initial\nviews", "Nav +\nimage", "Evidence\nQ", "Active\nreacq", "Report"]
    plt.figure(figsize=(13, 2.8))
    ax = plt.gca()
    ax.axis("off")
    for idx, step in enumerate(steps):
        x = idx * 1.65
        rect = plt.Rectangle((x, 0.55), 1.25, 0.72, facecolor="#dfe8f3", edgecolor="#28445f", linewidth=1.5)
        ax.add_patch(rect)
        ax.text(x + 0.625, 0.91, step, ha="center", va="center", fontsize=10)
        if idx < len(steps) - 1:
            ax.annotate("", xy=(x + 1.52, 0.91), xytext=(x + 1.28, 0.91), arrowprops={"arrowstyle": "->", "lw": 1.5})
    ax.set_xlim(-0.15, 10.9)
    ax.set_ylim(0.3, 1.5)
    save_current(path)


def figure_scene_overview(path):
    plt.figure(figsize=(9.5, 5))
    ax = plt.gca()
    ax.set_title("Airport Apron Inspection Scene Overview")
    ax.set_facecolor("#d7d9d9")
    objects = {
        "tire": (2.4, 0.0, "black"),
        "front chock": (2.0, 0.0, "orange"),
        "rear chock": (2.8, 0.0, "orange"),
        "landing gear": (2.4, 0.25, "silver"),
        "ground line": (2.25, -0.35, "white"),
        "occluder/light challenge": (1.95, -0.18, "red"),
    }
    for label, (x, y, color) in objects.items():
        ax.scatter([x], [y], s=180, c=color, edgecolors="k", label=label)
        ax.text(x + 0.05, y + 0.04, label, fontsize=8)
    init = np.array([[0.6 + i * 0.3, -1.25 + (i % 3) * 0.55] for i in range(8)])
    reacq = np.array([[1.25, -0.75], [1.50, 0.80], [2.05, -0.95]])
    ax.scatter(init[:, 0], init[:, 1], marker="^", c="#2c9c55", label="initial views")
    ax.scatter(reacq[:, 0], reacq[:, 1], marker="*", c="#2358c6", s=160, label="reacq views")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)
    save_current(path)


def image_collage(path, image_paths, title, captions=None):
    if captions is None:
        captions = [Path(p).stem for p in image_paths]
    tiles = []
    for img_path, caption in zip(image_paths, captions):
        img = cv2.imread(str(img_path))
        if img is None:
            img = np.full((240, 320, 3), 245, dtype=np.uint8)
        img = cv2.resize(img, (320, 240))
        cv2.rectangle(img, (0, 0), (319, 28), (20, 20, 20), -1)
        cv2.putText(img, caption[:34], (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        tiles.append(img)
    while len(tiles) < 4:
        tiles.append(np.full((240, 320, 3), 245, dtype=np.uint8))
    top = np.hstack(tiles[:2])
    bottom = np.hstack(tiles[2:4])
    canvas = np.vstack([top, bottom])
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1] - 1, canvas.shape[0] - 1), (40, 40, 40), 2)
    cv2.putText(canvas, title, (18, canvas.shape[0] - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (30, 30, 30), 2)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), canvas)


def figure_semantic_examples(path, evidence_rows):
    chosen = []
    captions = []
    seen = set()
    for row in evidence_rows:
        cls = row.get("object_class")
        if cls in {"tire", "wheel_chock", "landing_gear", "ground_line"} and cls not in seen:
            chosen.append(row["debug_image_path"])
            captions.append(f"{cls} bbox conf={float(fnum(row.get('visibility_score'))):.2f}")
            seen.add(cls)
    image_collage(path, chosen, "Semantic color/depth detection examples", captions)


def figure_quality_demo(path, evidence_rows):
    row = next((r for r in evidence_rows if r.get("failure_reason") in {"occlusion", "target_too_small", "exposure_low", "angle_low"}), evidence_rows[0])
    img = cv2.imread(row["debug_image_path"])
    if img is None:
        img = np.full((480, 640, 3), 255, dtype=np.uint8)
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    scores = [
        ("visibility", fnum(row["visibility_score"])),
        ("scale", fnum(row["scale_score"])),
        ("complete", fnum(row["completeness_score"])),
        ("sharp", fnum(row["sharpness_score"])),
        ("exposure", fnum(row["exposure_score"])),
        ("angle", fnum(row["angle_score"])),
        ("Q", fnum(row["q_total"])),
    ]
    plt.figure(figsize=(11, 4.5))
    plt.subplot(1, 2, 1)
    plt.imshow(img)
    plt.axis("off")
    plt.title(f"{row['inspection_item']} / {row['failure_reason']}")
    plt.subplot(1, 2, 2)
    plt.bar([s[0] for s in scores], [s[1] for s in scores], color="#4f87c2")
    plt.ylim(0, 1)
    plt.xticks(rotation=35, ha="right")
    plt.title("Evidence Quality Breakdown")
    save_current(path)


def figure_before_after(path, reacq_rows, evidence_rows):
    cases = []
    for reason in ["occlusion", "target_too_small", "exposure_low", "angle_low"]:
        best = None
        for row in reacq_rows:
            if row.get("failure_reason") == reason:
                if best is None or fnum(row["score_gain"]) > fnum(best["score_gain"]):
                    best = row
        if best:
            before = next((e for e in evidence_rows if e["run_id"] == best["run_id"] and e["object_id"] == best["object_id"] and e["inspection_item"] == best["inspection_item"] and e["before_or_after"] == "before"), None)
            after = next((e for e in evidence_rows if e["run_id"] == best["run_id"] and e["object_id"] == best["object_id"] and e["inspection_item"] == best["inspection_item"] and e["before_or_after"] == "after"), None)
            if before and after:
                cases.append((before["debug_image_path"], after["debug_image_path"], f"{reason} dQ={fnum(best['score_gain']):.2f}"))
    tiles = []
    for before_path, after_path, caption in cases[:4]:
        before = cv2.imread(before_path)
        after = cv2.imread(after_path)
        if before is None or after is None:
            continue
        before = cv2.resize(before, (260, 190))
        after = cv2.resize(after, (260, 190))
        pair = np.hstack([before, after])
        cv2.rectangle(pair, (0, 0), (pair.shape[1], 28), (20, 20, 20), -1)
        cv2.putText(pair, caption, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)
        tiles.append(pair)
    while len(tiles) < 4:
        tiles.append(np.full((190, 520, 3), 245, dtype=np.uint8))
    canvas = np.vstack(tiles)
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), canvas)


def figure_viewpoints(path, candidate_rows):
    selected = [r for r in candidate_rows if truthy(r.get("selected"))][:1]
    reacq_id = selected[0]["reacq_id"] if selected else ""
    rows = [r for r in candidate_rows if r.get("reacq_id") == reacq_id] or candidate_rows[:5]
    plt.figure(figsize=(7, 6))
    for row in rows:
        color = "#1f77b4" if truthy(row.get("selected")) else "#bbbbbb"
        marker = "*" if truthy(row.get("selected")) else "o"
        plt.scatter(fnum(row["candidate_x"]), fnum(row["candidate_y"]), c=color, marker=marker, s=160 if marker == "*" else 70)
        plt.text(fnum(row["candidate_x"]) + 0.02, fnum(row["candidate_y"]) + 0.02, row["candidate_id"], fontsize=8)
    plt.scatter([2.4], [0.0], c="black", marker="x", s=120, label="target")
    plt.title("Candidate Reacquisition Viewpoint Selection")
    plt.xlabel("x (m)")
    plt.ylabel("y (m)")
    plt.grid(True, alpha=0.3)
    save_current(path)


def figure_trajectory(path, nav_rows):
    plt.figure(figsize=(8, 6))
    for method in ["fixed", "random_reacq", "ours"]:
        run = next((r["run_id"] for r in read_csv(path.parent.parent / "all_results.csv") if r["scene_name"] == "apron_occlusion" and r["method_name"] == method), "")
        rows = [r for r in nav_rows if r["run_id"] == run]
        if not rows:
            continue
        xs = [fnum(r["arrived_x"]) for r in rows]
        ys = [fnum(r["arrived_y"]) for r in rows]
        plt.plot(xs, ys, marker="o", label=METHOD_LABELS[method])
    plt.title("Trajectory Comparison")
    plt.xlabel("x (m)")
    plt.ylabel("y (m)")
    plt.grid(True, alpha=0.3)
    plt.legend()
    save_current(path)


def grouped_bar(path, rows, metric_column, title, ylabel):
    scene_method = grouped([r for r in rows if r["scene_name"] in MAIN_SCENES and r["method_name"] in MAIN_METHODS], "scene_name", "method_name")
    x = np.arange(len(MAIN_SCENES))
    width = 0.18
    plt.figure(figsize=(11, 5))
    for idx, method in enumerate(MAIN_METHODS):
        means = []
        stds = []
        for scene in MAIN_SCENES:
            m, s = mean_std(scene_method.get((scene, method), []), metric_column)
            means.append(m)
            stds.append(s)
        plt.bar(x + (idx - 1.5) * width, means, width, yerr=stds, capsize=3, label=METHOD_LABELS[method])
    plt.title(title)
    plt.ylabel(ylabel)
    plt.xticks(x, [s.replace("apron_", "") for s in MAIN_SCENES], rotation=15)
    plt.ylim(0, 1.05 if "quality" in metric_column or "coverage" in metric_column else None)
    plt.legend(ncol=4, fontsize=8)
    save_current(path)


def figure_quality_gain(path, reacq_rows):
    by_reason = defaultdict(list)
    for row in reacq_rows:
        by_reason[row["failure_reason"]].append(fnum(row["score_gain"]))
    reasons = ["occlusion", "target_too_small", "exposure_low", "angle_low"]
    means = [sum(by_reason[r]) / float(len(by_reason[r]) or 1) for r in reasons]
    plt.figure(figsize=(8, 5))
    plt.bar(reasons, means, color="#3f82bd")
    plt.axhline(0.20, color="red", linestyle="--", label="0.20 target")
    plt.ylabel("Mean Delta_Q")
    plt.title("Quality Gain by Failure Type")
    plt.xticks(rotation=20, ha="right")
    plt.legend()
    save_current(path)


def figure_tradeoff(path, rows):
    main = [r for r in rows if r["scene_name"] in MAIN_SCENES and r["method_name"] in MAIN_METHODS]
    methods = MAIN_METHODS
    reacq = [mean_std([r for r in main if r["method_name"] == m], "num_reacquisition")[0] for m in methods]
    times = [mean_std([r for r in main if r["method_name"] == m], "inspection_time")[0] for m in methods]
    dist = [mean_std([r for r in main if r["method_name"] == m], "travel_distance")[0] for m in methods]
    x = np.arange(len(methods))
    plt.figure(figsize=(9, 5))
    plt.bar(x - 0.22, reacq, 0.22, label="reacq")
    plt.bar(x, [t / 60.0 for t in times], 0.22, label="time min")
    plt.bar(x + 0.22, dist, 0.22, label="distance m")
    plt.xticks(x, [METHOD_LABELS[m] for m in methods])
    plt.title("Reacquisition Count / Time / Distance Tradeoff")
    plt.legend()
    save_current(path)


def figure_ablation(path, ablation_rows):
    methods = [row["method_name"] for row in ablation_rows]
    x = np.arange(len(methods))
    plt.figure(figsize=(11, 5))
    plt.bar(x - 0.22, [fnum(r["ECR"]) for r in ablation_rows], 0.22, label="ECR")
    plt.bar(x, [fnum(r["Mean_Q"]) for r in ablation_rows], 0.22, label="Mean Q")
    plt.bar(x + 0.22, [fnum(r["RecoveryRate"]) for r in ablation_rows], 0.22, label="Recovery")
    plt.xticks(x, [METHOD_LABELS.get(m, m) for m in methods], rotation=18, ha="right")
    plt.ylim(0, 1.05)
    plt.title("Ablation Results")
    plt.legend()
    save_current(path)


def figure_threshold(path, threshold_rows):
    plt.figure(figsize=(8.5, 5))
    for method in MAIN_METHODS:
        rows = [r for r in threshold_rows if r["method_name"] == method]
        rows.sort(key=lambda r: fnum(r["threshold"]))
        plt.plot([fnum(r["threshold"]) for r in rows], [fnum(r["ECR"]) for r in rows], marker="o", label=f"{METHOD_LABELS[method]} ECR")
    ax = plt.gca()
    ax2 = ax.twinx()
    ours = sorted([r for r in threshold_rows if r["method_name"] == "ours"], key=lambda r: fnum(r["threshold"]))
    ax2.plot([fnum(r["threshold"]) for r in ours], [fnum(r["Num_Reacquisition"]) for r in ours], marker="s", color="black", linestyle="--", label="Ours reacq")
    ax.set_xlabel("Q threshold")
    ax.set_ylabel("ECR")
    ax2.set_ylabel("Num_Reacquisition")
    ax.set_ylim(0.55, 1.0)
    ax.set_title("Threshold Sensitivity")
    ax.legend(loc="lower left", fontsize=8)
    ax2.legend(loc="upper right", fontsize=8)
    save_current(path)


def figure_failure_cases(path, evidence_rows):
    selected = []
    captions = []
    for reason in ["detection_failed", "navigation_failed", "occlusion", "exposure_low"]:
        row = next((r for r in evidence_rows if r.get("failure_reason") == reason), None)
        if row:
            selected.append(row["debug_image_path"])
            captions.append(reason)
    image_collage(path, selected, "Failure cases kept for discussion", captions)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--workspace", default="")
    args = parser.parse_args()
    ws = Path(args.workspace).expanduser().resolve() if args.workspace else workspace_root()
    out = all_results_dir(ws)
    figures = out / "figures"
    figures.mkdir(parents=True, exist_ok=True)

    all_rows = read_csv(out / "all_results.csv")
    evidence = read_csv(out / "all_evidence_detail.csv")
    nav = read_csv(out / "all_nav_result.csv")
    reacq = read_csv(out / "all_reacquisition_result.csv")
    candidates = read_csv(out / "all_viewpoint_candidates.csv")
    ablation = read_csv(out / "ablation_results.csv")
    threshold = read_csv(out / "threshold_sensitivity.csv")

    figure_pipeline(figures / "system_pipeline.png")
    figure_scene_overview(figures / "scene_overview.png")
    figure_semantic_examples(figures / "semantic_detection_examples.png", evidence)
    figure_quality_demo(figures / "evidence_quality_demo.png", evidence)
    figure_before_after(figures / "reacquisition_before_after_cases.png", reacq, evidence)
    figure_viewpoints(figures / "viewpoint_selection_demo.png", candidates)
    figure_trajectory(figures / "trajectory_comparison.png", nav)
    grouped_bar(figures / "ecr_comparison.png", all_rows, "evidence_coverage_after", "Evidence Coverage Rate", "ECR")
    grouped_bar(figures / "mean_quality_comparison.png", all_rows, "mean_quality_after", "Mean Evidence Quality", "Mean Q")
    figure_quality_gain(figures / "quality_gain_comparison.png", reacq)
    figure_tradeoff(figures / "reacquisition_count_time_tradeoff.png", all_rows)
    figure_ablation(figures / "ablation_results.png", ablation)
    figure_threshold(figures / "threshold_sensitivity.png", threshold)
    figure_failure_cases(figures / "failure_cases.png", evidence)

    for png in figures.glob("*.png"):
        copy_root(png, out)
    print(f"figures={len(list(figures.glob('*.png')))}")
    print(f"figure_dir={figures}")


if __name__ == "__main__":
    main()
