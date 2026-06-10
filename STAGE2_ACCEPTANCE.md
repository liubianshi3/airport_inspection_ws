# Stage 2 Acceptance: Airport Apron Simulation World

Date: 2026-06-05

## Scope

Stage 2 adds a local airport-apron Gazebo world around the official Waveshare UGV Rover simulation stack. The goal is to keep the vehicle, sensors, TF, and Nav2 integration from the official packages while adding airport-inspection objects, a local map, and deterministic semantic anchors for MVP development.

## Added Packages

- `airport_worlds`
- `airport_inspection_bringup`
- `airport_inspection_msgs`
- `semantic_anchor_detection`
- `inspection_planner`
- `inspection_manager`
- `airport_inspection_tools`
- `evidence_quality`

The official Waveshare packages remain in:

```text
/home/dell/airport_inspection_ws/src/ugv_ws_official
```

Branch:

```text
ros2-humble-develop
```

## Airport Worlds

Installed worlds:

- `apron_empty.world`
- `apron_basic.world`
- `apron_occlusion.world`
- `apron_lighting.world`
- `apron_scale_angle.world`

Installed custom models:

- `aircraft_tire`
- `wheel_chock`
- `landing_gear_mock`
- `ground_line`
- `inspection_marker`

Navigation map:

```text
airport_worlds/maps/apron_map.yaml
airport_worlds/maps/apron_map.pgm
```

## Launch

```bash
source /home/dell/airport_inspection_ws/setup_airport_inspection_env.zsh
ros2 launch airport_inspection_bringup airport_sim.launch.py world:=apron_basic.world
```

Observed result:

- Official `ugv_rover` spawned successfully.
- Custom airport-apron models were present in Gazebo.
- Official sensor topics remained available.
- Local Gazebo model path resolved both official and airport-world models.

## Semantic Anchors and Goals

Standalone anchor/goal checks confirmed:

- `gazebo_truth_anchor_node` published 5 semantic anchors.
- `initial_viewpoint_generator` published 9 initial inspection goals.
- Anchors covered tire, front/rear wheel chocks, landing gear, and ground line.
- Goal ordering was changed to a path-friendly order: front views first, then side views, then oblique views.

## Configuration Validation

Command:

```bash
source /home/dell/airport_inspection_ws/setup_airport_inspection_env.zsh
ros2 run airport_inspection_tools validate_inspection_config \
  --config /home/dell/airport_inspection_ws/src/airport_inspection_bringup/config/inspection_items.yaml
```

Result:

```text
OK: 4 inspection object configs valid
```

## Evidence Files

Saved under:

```text
/home/dell/airport_inspection_debug/stage2/
```

Files:

- `topic_list_basic.txt`
- `key_topic_info_basic.txt`
- `model_list_basic.txt`
- `model_poses_basic.txt`

## Stage 2 Status

Passed for MVP simulation use on the development machine.

