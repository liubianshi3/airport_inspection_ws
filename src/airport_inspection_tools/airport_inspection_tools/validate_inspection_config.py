import argparse
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    path = Path(args.config)
    data = yaml.safe_load(path.read_text()) or {}
    objects = data.get("objects", {})
    errors = []
    for name, cfg in objects.items():
        if not cfg.get("class_name"):
            errors.append(f"{name}: missing class_name")
        if not cfg.get("required_items"):
            errors.append(f"{name}: missing required_items")
        threshold = cfg.get("threshold")
        if threshold is None or not (0.0 <= float(threshold) <= 1.0):
            errors.append(f"{name}: threshold must be in [0, 1]")
        if "priority" not in cfg:
            errors.append(f"{name}: missing priority")
    if not objects:
        errors.append("missing objects")
    if errors:
        for error in errors:
            print(f"ERROR: {error}")
        raise SystemExit(1)
    print(f"OK: {len(objects)} inspection object configs valid")
