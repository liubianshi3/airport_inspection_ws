import argparse
import shutil
from pathlib import Path

import cv2
import numpy as np

from .v22_common import all_results_dir, fnum, read_csv, truthy, workspace_root, write_csv


def pair_image(before_path, after_path, caption, out_path):
    before = cv2.imread(str(before_path))
    after = cv2.imread(str(after_path))
    if before is None:
        before = np.full((240, 320, 3), 245, dtype=np.uint8)
    if after is None:
        after = np.full((240, 320, 3), 245, dtype=np.uint8)
    before = cv2.resize(before, (360, 260))
    after = cv2.resize(after, (360, 260))
    canvas = np.hstack([before, after])
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1] - 1, 34), (20, 20, 20), -1)
    cv2.putText(canvas, caption[:90], (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 1)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), canvas)


def find_evidence(evidence, run_id, object_id, item, after):
    target = "after" if after else "before"
    return next(
        (
            row for row in evidence
            if row["run_id"] == run_id
            and row["object_id"] == object_id
            and row["inspection_item"] == item
            and row["before_or_after"] == target
        ),
        None,
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--workspace", default="")
    args = parser.parse_args()
    ws = Path(args.workspace).expanduser().resolve() if args.workspace else workspace_root()
    out = all_results_dir(ws)
    cases_dir = out / "representative_cases"
    if cases_dir.exists():
        shutil.rmtree(cases_dir)
    cases_dir.mkdir(parents=True, exist_ok=True)

    evidence = read_csv(out / "all_evidence_detail.csv")
    reacq = read_csv(out / "all_reacquisition_result.csv")
    detection = read_csv(out / "all_detection_result.csv")
    summary_rows = []

    for reason in ["occlusion", "target_too_small", "exposure_low", "angle_low"]:
        candidates = [row for row in reacq if row["failure_reason"] == reason and truthy(row["reacquisition_success"])]
        candidates.sort(key=lambda row: fnum(row["score_gain"]), reverse=True)
        if not candidates:
            continue
        best = candidates[0]
        before = find_evidence(evidence, best["run_id"], best["object_id"], best["inspection_item"], after=False)
        after = find_evidence(evidence, best["run_id"], best["object_id"], best["inspection_item"], after=True)
        if before and after:
            out_path = cases_dir / f"{reason}_best_before_after.png"
            pair_image(before["debug_image_path"], after["debug_image_path"], f"{reason}: Q {best['old_score']} -> {best['new_score']} dQ={best['score_gain']}", out_path)
            summary_rows.append({
                "case_type": reason,
                "run_id": best["run_id"],
                "object_id": best["object_id"],
                "inspection_item": best["inspection_item"],
                "score_gain": best["score_gain"],
                "output_image": str(out_path),
            })

    failed_reacq = next((row for row in reacq if not truthy(row["reacquisition_success"])), None)
    if failed_reacq:
        before = find_evidence(evidence, failed_reacq["run_id"], failed_reacq["object_id"], failed_reacq["inspection_item"], after=False)
        after = find_evidence(evidence, failed_reacq["run_id"], failed_reacq["object_id"], failed_reacq["inspection_item"], after=True)
        if before and after:
            out_path = cases_dir / "reacquisition_failure_case.png"
            pair_image(before["debug_image_path"], after["debug_image_path"], "reacquisition failure / unresolved case", out_path)
            summary_rows.append({
                "case_type": "reacquisition_failure",
                "run_id": failed_reacq["run_id"],
                "object_id": failed_reacq["object_id"],
                "inspection_item": failed_reacq["inspection_item"],
                "score_gain": failed_reacq["score_gain"],
                "output_image": str(out_path),
            })

    det_fail = next((row for row in detection if not truthy(row["detection_success"])), None)
    if det_fail and det_fail.get("debug_image_path"):
        src = Path(det_fail["debug_image_path"])
        dst = cases_dir / "detection_failure_case.png"
        if src.exists():
            shutil.copy2(src, dst)
            summary_rows.append({
                "case_type": "detection_failure",
                "run_id": det_fail["run_id"],
                "object_id": det_fail["object_id"],
                "inspection_item": "",
                "score_gain": "",
                "output_image": str(dst),
            })

    write_csv(cases_dir / "representative_cases.csv", ["case_type", "run_id", "object_id", "inspection_item", "score_gain", "output_image"], summary_rows)
    print(f"representative_cases={len(summary_rows)}")
    print(f"case_dir={cases_dir}")


if __name__ == "__main__":
    main()
