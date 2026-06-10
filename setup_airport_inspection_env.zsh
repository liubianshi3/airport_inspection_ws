#!/usr/bin/env zsh

source /opt/ros/humble/setup.zsh
source /home/dell/airport_inspection_ws/install/setup.zsh

export UGV_MODEL=${UGV_MODEL:-ugv_rover}

# Gazebo classic can stall while querying the online model database.
# Keep stage-0 simulation self-contained on the development machine.
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="/usr/share/gazebo-11/models:/home/dell/airport_inspection_ws/install/airport_worlds/share/airport_worlds/models:/home/dell/airport_inspection_ws/install/ugv_description/share:/home/dell/airport_inspection_ws/install/ugv_gazebo/share/ugv_gazebo/models:${GAZEBO_MODEL_PATH:-}"
