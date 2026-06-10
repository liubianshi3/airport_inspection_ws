#!/usr/bin/env zsh
# Run tire-only prior+YOLO inspection experiment
# YOLO only for image confirmation; positions from config prior.
# Usage: ./run_prior_yolo_experiment.sh [run_id]

set -e

RUN_ID="${1:-tire_prior_yolo_run_001}"
MODEL_PATH="/home/dell/airport_inspection_ws/experiment_data/yolo_runs/tire_yolov8n/weights/best.pt"
BRINGUP_DIR="/home/dell/airport_inspection_ws/src/airport_inspection_bringup"
WS_DIR="/home/dell/airport_inspection_ws"

echo "=== Prior+YOLO Experiment: ${RUN_ID} ==="

source "${WS_DIR}/scripts/gazebo_render_display.zsh"
airport_start_gazebo_render_display
trap airport_stop_gazebo_render_display EXIT

# Source ROS and workspace
source /opt/ros/humble/setup.zsh
source "${WS_DIR}/install/setup.zsh"

# Activate venv
source "${WS_DIR}/.venv_yolo_ros/bin/activate"
export PYTHONPATH="${WS_DIR}/.venv_yolo_ros/lib/python3.10/site-packages:${PYTHONPATH:-}"

# Launch full experiment with prior anchor mode
ros2 launch airport_inspection_bringup full_experiment.launch.py \
  world:=airport_visual_demo.world \
  anchor_mode:=prior \
  model_path:="${MODEL_PATH}" \
  experiment_config:="${BRINGUP_DIR}/config/experiment_config_tire_prior_yolo.yaml" \
  inspection_items:="${BRINGUP_DIR}/config/inspection_items_tire_only.yaml" \
  method:=ours \
  run_id:="${RUN_ID}" \
  max_initial_goals:=0 \
  enable_search_scan:=false \
  search_max_time_s:=0.0 \
  anchor_gate_mode:=none \
  sim_gui:=false \
  nav_rviz:=false

echo "=== Experiment ${RUN_ID} complete ==="
