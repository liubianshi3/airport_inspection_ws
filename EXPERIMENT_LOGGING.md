# Experiment Logging Infrastructure

Date: 2026-06-06

## Purpose

This workspace is intended for paper-oriented experiments, not only for running a demo. All experiment outputs must be saved under the workspace root:

```text
/home/dell/airport_inspection_ws/experiment_data/
```

No experiment data should be written into package source directories or temporary folders.

## Module

The shared logging module is:

```text
src/inspection_manager/inspection_manager/experiment_logger.py
```

It provides:

- `create_run_dir(run_id)`
- `save_config_snapshot(config_paths)`
- `log_system_status(...)`
- `log_navigation_result(...)`
- `log_evidence_detail(...)`
- `log_reacquisition_result(...)`
- `save_image(...)`
- `generate_experiment_summary(...)`
- `generate_markdown_report(...)`

Workspace root detection order:

1. `AIRPORT_INSPECTION_WS`
2. First parent directory containing `src/`, `build/`, and `install/`
3. Current working directory with a warning

## Fake Run Verification

Command:

```bash
source /home/dell/airport_inspection_ws/setup_airport_inspection_env.zsh
ros2 run inspection_manager fake_experiment_run
```

Verified output:

```text
/home/dell/airport_inspection_ws/experiment_data/fake_run_logger_smoke
```

The fake run generated:

- `images/raw/`
- `images/debug_bbox/`
- `images/before_reacquisition/`
- `images/after_reacquisition/`
- `metrics/experiment_result.csv`
- `metrics/evidence_detail.csv`
- `metrics/nav_result.csv`
- `metrics/reacquisition_result.csv`
- `metrics/system_status.csv`
- `reports/inspection_report.json`
- `reports/inspection_report.csv`
- `reports/inspection_report.md`
- `figures/trajectory.png`
- `figures/evidence_score_bar.png`
- `figures/before_after_reacquisition.png`
- `figures/inspection_points.png`
- `config_snapshot/*.yaml`
- `rosbag/run.bag`
- `README.md`

Aggregate placeholder figures are created under:

```text
/home/dell/airport_inspection_ws/experiment_data/all_results/
```

## Current Integration Status

The logging infrastructure and fake run are implemented and verified. The next required engineering step is to refactor `task_manager_node.py` so all real V1/V2 experiment outputs go through `ExperimentLogger` instead of writing CSV, images, and reports directly.

