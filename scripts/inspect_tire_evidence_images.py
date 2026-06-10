#!/usr/bin/env python3
import argparse
import csv
from pathlib import Path

import cv2


def detect_tires(model, image, conf_threshold):
    results = model.predict(image, conf=conf_threshold, verbose=False)
    detections = []
    if not results:
        return detections
    result = results[0]
    boxes = getattr(result, "boxes", None)
    if boxes is None:
        return detections
    names = getattr(result, "names", {}) or {}
    for box in boxes:
        cls_id = int(box.cls[0])
        class_name = str(names.get(cls_id, cls_id))
        if class_name != "tire":
            continue
        xyxy = box.xyxy[0].cpu().numpy().tolist()
        x1, y1, x2, y2 = [float(v) for v in xyxy]
        detections.append({
            "confidence": float(box.conf[0]),
            "x": x1,
            "y": y1,
            "w": max(0.0, x2 - x1),
            "h": max(0.0, y2 - y1),
        })
    detections.sort(key=lambda d: (d["confidence"], d["w"] * d["h"]), reverse=True)
    return detections


def bbox_touches_edge(det, width, height, margin_px):
    if det is None:
        return False
    x, y, w, h = det["x"], det["y"], det["w"], det["h"]
    return x <= margin_px or y <= margin_px or x + w >= width - margin_px or y + h >= height - margin_px


def draw_debug(image, det, text):
    out = image.copy()
    if det is not None:
        x, y, w, h = [int(round(det[k])) for k in ("x", "y", "w", "h")]
        cv2.rectangle(out, (x, y), (x + w, y + h), (0, 255, 0), 2)
    cv2.putText(out, text, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    return out


def failure_reason(best, area_ratio, touches_edge, full_view_ok, min_area, max_area):
    if best is None:
        return "target_missing"
    if touches_edge:
        return "bbox_touches_edge"
    if area_ratio < min_area:
        return "target_too_small"
    if area_ratio > max_area:
        return "target_too_large"
    if not full_view_ok:
        return "full_view_failed"
    return ""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--run-dir",
        default="/home/dell/airport_inspection_ws/experiment_data/tire_yolo_depth_predefined_search_run_003",
    )
    parser.add_argument(
        "--model",
        default="/home/dell/airport_inspection_ws/experiment_data/yolo_runs/tire_yolov8n/weights/best.pt",
    )
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--min-area-ratio", type=float, default=0.01)
    parser.add_argument("--full-view-min-area", type=float, default=0.03)
    parser.add_argument("--full-view-max-area", type=float, default=0.25)
    parser.add_argument("--edge-margin-px", type=int, default=12)
    args = parser.parse_args()

    from ultralytics import YOLO

    run_dir = Path(args.run_dir)
    images_dir = run_dir / "images"
    metrics_dir = run_dir / "metrics"
    debug_dir = run_dir / "debug_images"
    metrics_dir.mkdir(parents=True, exist_ok=True)
    debug_dir.mkdir(parents=True, exist_ok=True)

    model = YOLO(str(Path(args.model).expanduser()))
    rows = []
    for image_path in sorted(images_dir.glob("*.jpg")):
        image = cv2.imread(str(image_path))
        if image is None:
            continue
        height, width = image.shape[:2]
        detections = detect_tires(model, image, args.conf)
        best = detections[0] if detections else None
        area_ratio = (best["w"] * best["h"] / float(width * height)) if best else 0.0
        touches_edge = bbox_touches_edge(best, width, height, args.edge_margin_px)
        center_error = (
            ((best["x"] + best["w"] * 0.5) - width * 0.5) / float(max(1, width))
            if best
            else 0.0
        )
        full_view_ok = (
            best is not None
            and area_ratio >= args.full_view_min_area
            and area_ratio <= args.full_view_max_area
            and not touches_edge
        )
        reason = failure_reason(
            best,
            area_ratio,
            touches_edge,
            full_view_ok,
            args.full_view_min_area,
            args.full_view_max_area,
        )
        row = {
            "image_path": str(image_path),
            "image_width": width,
            "image_height": height,
            "detected_tire_count": len(detections),
            "max_confidence": round(float(best["confidence"]), 4) if best else 0.0,
            "bbox_x": round(float(best["x"]), 2) if best else "",
            "bbox_y": round(float(best["y"]), 2) if best else "",
            "bbox_w": round(float(best["w"]), 2) if best else "",
            "bbox_h": round(float(best["h"]), 2) if best else "",
            "bbox_area_ratio": round(float(area_ratio), 5),
            "bbox_center_error": round(float(center_error), 4),
            "bbox_touches_edge": bool(touches_edge),
            "full_view_ok": bool(full_view_ok),
            "failure_reason": reason,
        }
        rows.append(row)
        text = (
            f"tire={len(detections)} conf={row['max_confidence']} "
            f"area={row['bbox_area_ratio']} full={full_view_ok} {reason}"
        )
        debug = draw_debug(image, best, text)
        cv2.imwrite(str(debug_dir / f"evidence_yolo_check_{image_path.stem}.jpg"), debug)

    out_csv = metrics_dir / "evidence_yolo_check.csv"
    fieldnames = [
        "image_path",
        "image_width",
        "image_height",
        "detected_tire_count",
        "max_confidence",
        "bbox_x",
        "bbox_y",
        "bbox_w",
        "bbox_h",
        "bbox_area_ratio",
        "bbox_center_error",
        "bbox_touches_edge",
        "full_view_ok",
        "failure_reason",
    ]
    with out_csv.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"Wrote {out_csv}")


if __name__ == "__main__":
    main()
