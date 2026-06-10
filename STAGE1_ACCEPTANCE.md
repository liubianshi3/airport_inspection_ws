# Stage 1 Acceptance: Map Loading and Nav2 Navigation

Date: 2026-06-05

## Launch

Simulation:

```bash
source ~/airport_inspection_ws/setup_airport_inspection_env.zsh
ros2 launch ugv_gazebo bringup.launch.py
```

Navigation:

```bash
source ~/airport_inspection_ws/setup_airport_inspection_env.zsh
ros2 launch ugv_gazebo nav.launch.py use_localization:=amcl use_localplan:=dwa
```

## Map

Official Gazebo map loaded from:

```text
~/airport_inspection_ws/install/ugv_gazebo/share/ugv_gazebo/maps/map.yaml
```

Observed map metadata:

- Frame: `map`
- Resolution: `0.05 m/cell`
- Size: `311 x 300`
- Origin: `(-8.25, -4.18, 0)`

## Nav2 Lifecycle

Observed active lifecycle nodes:

- `/map_server`: `active [3]`
- `/amcl`: `active [3]`
- `/controller_server`: `active [3]`
- `/planner_server`: `active [3]`
- `/bt_navigator`: `active [3]`
- `/waypoint_follower`: `active [3]`
- `/velocity_smoother`: `active [3]`

## Nav2 Actions

Observed actions:

- `/navigate_to_pose`
- `/navigate_through_poses`
- `/follow_waypoints`
- `/compute_path_to_pose`
- `/compute_path_through_poses`
- `/follow_path`

## Navigation Checks

Single-goal check:

```text
/navigate_to_pose target: (-0.6, 0.0, yaw 0)
status: SUCCEEDED
navigation_time: about 20.6 s
recoveries: 1
```

Multi-goal check:

```text
/navigate_through_poses targets:
  1. (-0.3, -0.1, yaw 0)
  2. (0.0, 0.0, yaw 0)
status: SUCCEEDED
```

## TF

`view_frames` confirmed:

- `map -> odom`
- `odom -> base_footprint`
- `base_footprint -> base_link`
- `base_link -> base_lidar_link`
- `base_link -> 3d_camera_link`
- `base_link -> pt_camera_link` through pan-tilt links

## Evidence Files

Saved under `/home/dell/airport_inspection_debug/stage1/`:

- `node_list.txt`
- `action_list.txt`
- `action_info.txt`
- `lifecycle_state.txt`
- `map_sample.txt`
- `robot_pose_before.txt`
- `robot_pose_after_nav.txt`
- `nav_goal_1.txt`
- `nav_goal_1_tail.txt`
- `nav_through_poses_1.txt`
- `frames_2026-06-05_16.58.59.pdf`

## Notes

- `ros2 action info /navigate_to_pose` hit a ROS CLI introspection error once, but the action appeared in `ros2 action list` and direct goal execution succeeded.
- The first single-goal test used `--feedback`, producing a large log. Later action tests avoid feedback unless needed.

## Stage 1 Status

Passed for development-machine simulation and MVP continuation.
