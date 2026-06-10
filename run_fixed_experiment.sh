#!/usr/bin/env zsh
# Run tire-only fixed viewpoint baseline experiment (Group C)
# Uses truth anchors but disables reacquisition → fixed viewpoints only
# Usage: ./run_fixed_experiment.sh [run_id]

set -e

RUN_ID="${1:-tire_fixed_run_001}"
BRINGUP_DIR="/home/dell/airport_inspection_ws/src/airport_inspection_bringup"
WS_DIR="/home/dell/airport_inspection_ws"

echo "=== Tire-only Fixed Viewpoint Baseline: ${RUN_ID} ==="

source "${WS_DIR}/scripts/gazebo_render_display.zsh"
airport_start_gazebo_render_display
trap airport_stop_gazebo_render_display EXIT

source /opt/ros/humble/setup.zsh
source "${WS_DIR}/install/setup.zsh"

source "${WS_DIR}/.venv_yolo_ros/bin/activate"
export PYTHONPATH="${WS_DIR}/.venv_yolo_ros/lib/python3.10/site-packages:${PYTHONPATH:-}"

ros2 launch airport_inspection_bringup full_experiment.launch.py \
  world:=airport_visual_demo.world \
  anchor_mode:=truth \
  experiment_config:="${BRINGUP_DIR}/config/experiment_config_tire_fixed.yaml" \
  inspection_items:="${BRINGUP_DIR}/config/inspection_items_tire_only.yaml" \
  method:=fixed_baseline \
  run_id:="${RUN_ID}" \
  max_initial_goals:=0 \
  sim_gui:=false \
  nav_rviz:=false

echo "=== Experiment ${RUN_ID} complete ==="
