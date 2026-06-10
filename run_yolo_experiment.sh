#!/usr/bin/env zsh
# Run tire-only YOLO-depth inspection experiment with auto search/scan
# Usage: ./run_yolo_experiment.sh [run_id]

set -e

RUN_ID="${1:-tire_yolo_depth_run_001}"
MODEL_PATH="/home/dell/airport_inspection_ws/experiment_data/yolo_runs/tire_yolov8n/weights/best.pt"
BRINGUP_DIR="/home/dell/airport_inspection_ws/src/airport_inspection_bringup"
WS_DIR="/home/dell/airport_inspection_ws"

echo "=== Tire-only YOLO-depth Experiment: ${RUN_ID} ==="

source "${WS_DIR}/scripts/gazebo_render_display.zsh"
airport_start_gazebo_render_display
trap airport_stop_gazebo_render_display EXIT

# Source ROS and workspace
source /opt/ros/humble/setup.zsh
source "${WS_DIR}/install/setup.zsh"

# Activate venv (ultralytics/torch, with ROS packages via --system-site-packages)
source "${WS_DIR}/.venv_yolo_ros/bin/activate"
export PYTHONPATH="${WS_DIR}/.venv_yolo_ros/lib/python3.10/site-packages:${PYTHONPATH:-}"

# Launch full experiment with auto search/scan
ros2 launch airport_inspection_bringup full_experiment.launch.py \
  world:=airport_visual_demo.world \
  anchor_mode:=yolo_depth \
  model_path:="${MODEL_PATH}" \
  experiment_config:="${BRINGUP_DIR}/config/experiment_config_tire_yolo.yaml" \
  inspection_items:="${BRINGUP_DIR}/config/inspection_items_tire_only.yaml" \
  method:=ours \
  run_id:="${RUN_ID}" \
  max_initial_goals:=2 \
  enable_search_scan:=true \
  search_mode:=nav_patrol \
  search_max_time_s:=120.0 \
  anchor_gate_mode:=prior_corrected_yolo \
  sim_gui:=false \
  nav_rviz:=false

echo "=== Experiment ${RUN_ID} complete ==="
