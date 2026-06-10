# Airport Inspection MVP Acceptance

Date: 2026-06-05

## Summary

The first-week airport-inspection MVP is implemented in `/home/dell/airport_inspection_ws` on top of the official Waveshare UGV Rover ROS 2 Humble/Gazebo packages. The MVP runs a closed loop:

1. Spawn official `ugv_rover` in a custom airport apron world.
2. Publish semantic anchors for inspection objects.
3. Generate initial inspection viewpoints.
4. Navigate with Nav2 `/navigate_to_pose`.
5. Capture camera evidence.
6. Score evidence quality against inspection items.
7. Trigger reacquisition for failed evidence when applicable.
8. Write images, CSV metrics, and JSON/Markdown reports.

## Main Packages

- `airport_inspection_msgs`: semantic anchor, inspection goal, evidence score, state, and reacquisition messages.
- `airport_worlds`: airport apron worlds, object models, and apron navigation map.
- `airport_inspection_bringup`: launch files and YAML configs.
- `semantic_anchor_detection`: Gazebo-truth semantic anchor publisher for MVP simulation.
- `inspection_planner`: initial viewpoint generator.
- `inspection_manager`: end-to-end task manager, Nav2 action client, capture, scoring, reacquisition, and reporting.
- `airport_inspection_tools`: validation tools.
- `evidence_quality`: placeholder package for future extraction of evidence scoring.

## Run Commands

Build changed packages:

```bash
source /home/dell/airport_inspection_ws/setup_airport_inspection_env.zsh
colcon build --symlink-install --packages-select \
  ugv_description ugv_gazebo ugv_tools emcl2 robot_pose_publisher \
  airport_inspection_msgs airport_worlds airport_inspection_bringup \
  semantic_anchor_detection inspection_planner inspection_manager \
  airport_inspection_tools evidence_quality
```

Result on 2026-06-05:

```text
Summary: 13 packages finished
```

Run full MVP:

```bash
source /home/dell/airport_inspection_ws/setup_airport_inspection_env.zsh
ros2 launch airport_inspection_bringup full_experiment.launch.py \
  world:=apron_basic.world \
  method:=ours \
  run_id:=mvp_009_navfail_reacq
```

Run a one-goal smoke test:

```bash
source /home/dell/airport_inspection_ws/setup_airport_inspection_env.zsh
ros2 launch airport_inspection_bringup full_experiment.launch.py \
  world:=apron_basic.world \
  method:=ours \
  run_id:=mvp_smoke \
  max_initial_goals:=1
```

## Best Verified Run

Run:

```text
/home/dell/airport_inspection_ws/experiment_data/mvp_009_navfail_reacq
```

Report:

```text
/home/dell/airport_inspection_ws/experiment_data/mvp_009_navfail_reacq/reports/inspection_report.json
```

Metrics:

- Total items: `18`
- Passed items: `18`
- Failed items: `0`
- Evidence coverage: `1.0`
- Mean quality score: `0.9187722222222222`
- Initial navigation goals: `9/9` succeeded
- Reacquisition count: `0`
- Inspection time: `73.549 s`
- Report complete: `True`

Important files:

- `metrics/experiment_result.csv`
- `metrics/nav_result.csv`
- `metrics/evidence_detail.csv`
- `metrics/image_metadata.csv`
- `reports/inspection_report.json`
- `reports/inspection_report.md`
- `images/*_best.jpg`

## Reacquisition Evidence

Run:

```text
/home/dell/airport_inspection_ws/experiment_data/mvp_007_final18
```

This run exercised the quality-driven reacquisition loop:

- Initial inspection produced low-quality ground-line evidence.
- Three reacquisition goals were generated.
- Two reacquisition navigations succeeded.
- Coverage improved from `15/18` to `17/18`.
- One ground-line item remained failed due to `target_too_small` after the last reacquisition navigation timed out.

Report:

```text
/home/dell/airport_inspection_ws/experiment_data/mvp_007_final18/reports/inspection_report.json
```

## Recent Robustness Fixes

- The task manager now runs the experiment in a background thread so ROS callbacks can continue servicing Nav2 action futures.
- Navigation result waiting uses explicit timeout/cancel behavior.
- Reports refresh after each navigation/scoring event, so partial runs still leave usable CSV/JSON evidence.
- Mission-level reports count all required inspection items, including not-inspected items.
- Reacquisition can score all still-failing items for the same object from one reacquired image.
- Navigation failures now create `navigation_failed` evidence rows and enter the reacquisition candidate queue.

The last point is implemented and built after `mvp_008_final18_reacq` exposed that `not_inspected` items were previously report-only. `mvp_009_navfail_reacq` did not need this branch because all initial goals eventually succeeded.

## Known Limitations

- The semantic detector is Gazebo-truth based, not a trained YOLO/perception stack.
- Gazebo classic, RViz, and Nav2 component shutdown sometimes print cleanup-time errors after the task report has already been written.
- Nav2 side-view goals can be stochastic in this small custom map; retries/recovery helped in `mvp_009`, but multi-run robustness still needs hardening.
- Travel distance is currently reported as `null`.
- No physical Jetson or real UGV hardware run has been performed in this workspace.
- A full unfiltered `colcon build --symlink-install` of the entire official repository currently fails in optional `vizanti_server` because `rosbridge_suite` is not installed. The selected package build above is the validated MVP build path.

## MVP Status

Accepted as a development-machine first-week MVP. It demonstrates the full inspection loop, records reproducible evidence, and has at least one complete 18/18 run plus a separate run demonstrating reacquisition behavior.
