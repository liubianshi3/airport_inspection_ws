# Stage 0 Acceptance: Official UGV Rover Gazebo Simulation

Date: 2026-06-05

## Environment

- Workspace: `/home/dell/airport_inspection_ws`
- Official package source: `https://github.com/waveshareteam/ugv_ws.git`
- Branch: `ros2-humble-develop`
- ROS distro: `humble`
- Gazebo classic: `11.10.2`
- Built packages: `ugv_description`, `ugv_gazebo`, `ugv_tools`

Use this environment before launching:

```bash
source ~/airport_inspection_ws/setup_airport_inspection_env.zsh
```

The script sets `UGV_MODEL=ugv_rover`, disables Gazebo's online model database, and adds local model paths.

## Launch

```bash
source ~/airport_inspection_ws/setup_airport_inspection_env.zsh
ros2 launch ugv_gazebo bringup.launch.py
```

Observed result:

- `SpawnEntity: Successfully spawned entity [ugv_rover]`
- Diff-drive plugin subscribed to `/cmd_vel`
- Diff-drive plugin advertised `/odom`
- Camera, depth camera, laser, and IMU plugins started

## Discovered ROS Interfaces

Key topics:

- Velocity command: `/cmd_vel`
- Odometry: `/odom`
- LiDAR: `/scan`
- RGB image: `/camera/image_raw`
- RGB camera info: `/camera/camera_info`
- Depth image: `/camera/depth/image_raw`
- Depth camera info: `/camera/depth/camera_info`
- Point cloud: `/camera/points`
- Pan-tilt RGB image: `/pt_camera/image_raw`
- Pan-tilt camera info: `/pt_camera/camera_info`
- IMU: `/imu`
- TF: `/tf`

Key frames from `view_frames`:

- `odom -> base_footprint`
- `base_footprint -> base_link`
- `base_link -> base_lidar_link`
- `base_link -> base_imu_link`
- `base_link -> 3d_camera_link`
- `base_link -> pt_base_link -> pt_link1 -> pt_link2 -> pt_camera_link`

## Dynamic Checks

Sensor rates:

- `/odom`: about 100 Hz
- `/scan`: about 10 Hz
- `/camera/image_raw`: about 19-23 Hz
- `/camera/depth/image_raw`: about 24 Hz
- `/pt_camera/image_raw`: about 16 Hz after startup
- `/imu`: about 20 Hz

Motion test:

- Reverse command moved the robot about `1.246 m`
- Spin command changed yaw by about `0.905 rad`
- Result: `motion_pass=True`

## Evidence Files

Saved under `/home/dell/airport_inspection_debug/stage0/`:

- `environment_check.txt`
- `node_list.txt`
- `topic_list.txt`
- `service_list.txt`
- `action_list.txt`
- `key_topic_grep.txt`
- `key_topic_info.txt`
- `topic_hz.txt`
- `motion_test.txt`
- `frames_2026-06-05_16.50.30.pdf`

## Notes

- `ros2 --version` is not supported on this machine and returns an argument error. `ROS_DISTRO` and `ros2 doctor --report` were used instead.
- The first launch was slow because Gazebo classic tried to query `http://models.gazebosim.org/`. The environment script avoids this by setting `GAZEBO_MODEL_DATABASE_URI=""`.
- The official `ugv_tools keyboard_ctrl` starts and publishes zero-speed `/cmd_vel` messages in this tool-controlled PTY. Injected key presses did not produce non-zero messages through this automation channel, but direct `/cmd_vel` publishing drove the simulated rover and changed `/odom`, so the control chain is verified.

## Stage 0 Status

Passed for development-machine simulation.
