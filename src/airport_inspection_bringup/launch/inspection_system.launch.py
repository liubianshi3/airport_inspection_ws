import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory("airport_inspection_bringup")
    airport_worlds_dir = get_package_share_directory("airport_worlds")
    experiment_config = os.path.join(bringup_dir, "config", "experiment_config.yaml")
    inspection_items = os.path.join(bringup_dir, "config", "inspection_items.yaml")
    viewpoints = os.path.join(bringup_dir, "config", "viewpoint_templates.yaml")
    evidence = os.path.join(bringup_dir, "config", "evidence_threshold.yaml")
    sensors = os.path.join(bringup_dir, "config", "sensor_topics.yaml")
    default_map = os.path.join(airport_worlds_dir, "maps", "airport_visual_demo_nav_map.yaml")

    run_id = LaunchConfiguration("run_id")
    method = LaunchConfiguration("method")
    world = LaunchConfiguration("world")
    max_initial_goals = LaunchConfiguration("max_initial_goals")
    anchor_mode = LaunchConfiguration("anchor_mode")
    model_path = LaunchConfiguration("model_path")
    exp_cfg = LaunchConfiguration("experiment_config")
    insp_items = LaunchConfiguration("inspection_items")
    enable_search_scan = LaunchConfiguration("enable_search_scan")
    search_mode = LaunchConfiguration("search_mode")
    search_max_time_s = LaunchConfiguration("search_max_time_s")
    anchor_gate_mode = LaunchConfiguration("anchor_gate_mode")
    map_yaml_path = LaunchConfiguration("map_yaml_path")

    eff_exp_cfg = PythonExpression([
        "'", exp_cfg, "' if '", exp_cfg, "' != '' else '", experiment_config, "'"
    ])
    eff_insp_items = PythonExpression([
        "'", insp_items, "' if '", insp_items, "' != '' else '", inspection_items, "'"
    ])
    eff_map = PythonExpression([
        "'", map_yaml_path, "' if '", map_yaml_path, "' != '' else '", default_map, "'"
    ])

    is_yolo_depth = PythonExpression(["'", anchor_mode, "' == 'yolo_depth'"])
    is_prior = PythonExpression(["'", anchor_mode, "' == 'prior'"])
    search_scan_enabled = PythonExpression([
        "'", enable_search_scan, "' == 'true' and '", anchor_mode, "' == 'yolo_depth'"
    ])
    gate_enabled = PythonExpression([
        "'", anchor_gate_mode, "' != 'none' and '", anchor_mode, "' == 'yolo_depth'"
    ])
    yolo_output_topic = PythonExpression([
        "'/raw_semantic_anchors' if '", anchor_mode, "' == 'yolo_depth' and '",
        anchor_gate_mode, "' != 'none' else '/semantic_anchors'"
    ])
    anchor_consumer_topic = PythonExpression([
        "'/filtered_semantic_anchors' if '", anchor_mode, "' == 'yolo_depth' and '",
        anchor_gate_mode, "' != 'none' "
        "else '/semantic_anchors'"
    ])
    metrics_dir = PythonExpression([
        "'/home/dell/airport_inspection_ws/experiment_data/' + '", run_id, "' + '/metrics'"
    ])
    use_observation_vp = PythonExpression([
        "'", anchor_mode, "' == 'prior'"
    ])

    return LaunchDescription([
        DeclareLaunchArgument("run_id", default_value="test_001"),
        DeclareLaunchArgument("method", default_value="ours"),
        DeclareLaunchArgument("world", default_value="apron_basic.world"),
        DeclareLaunchArgument("max_initial_goals", default_value="0"),
        DeclareLaunchArgument("anchor_mode", default_value="truth"),
        DeclareLaunchArgument("model_path", default_value=""),
        DeclareLaunchArgument("experiment_config", default_value=""),
        DeclareLaunchArgument("inspection_items", default_value=""),
        DeclareLaunchArgument("enable_search_scan", default_value="true"),
        DeclareLaunchArgument("search_mode", default_value="nav_patrol"),
        DeclareLaunchArgument("search_max_time_s", default_value="60.0"),
        DeclareLaunchArgument("anchor_gate_mode", default_value="prior_corrected_yolo"),
        DeclareLaunchArgument("map_yaml_path", default_value=""),
        Node(
            package="semantic_anchor_detection",
            executable="gazebo_truth_anchor_node",
            name="gazebo_truth_anchor_node",
            output="screen",
            condition=IfCondition(PythonExpression(["'", anchor_mode, "' == 'truth'"])),
            parameters=[
                {
                    "experiment_config": eff_exp_cfg,
                    "sensor_topics": sensors,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="semantic_anchor_detection",
            executable="simple_vision_anchor_node",
            name="simple_vision_anchor_node",
            output="screen",
            condition=IfCondition(PythonExpression(["'", anchor_mode, "' == 'simple_vision'"])),
            parameters=[
                {
                    "experiment_config": eff_exp_cfg,
                    "sensor_topics": sensors,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="semantic_anchor_detection",
            executable="yolo_depth_anchor_node",
            name="yolo_depth_anchor_node",
            output="screen",
            condition=IfCondition(is_yolo_depth),
            parameters=[
                {
                    "model_path": model_path,
                    "image_topic": "/camera/image_raw",
                    "depth_topic": "/camera/depth/image_raw",
                    "camera_info_topic": "/camera/camera_info",
                    "camera_frame": "3d_camera_link",
                    "target_frame": "map",
                    "publish_rate_hz": 5.0,
                    "anchor_topic": yolo_output_topic,
                    "conf_threshold": 0.25,
                    "class_filter": "tire",
                    "projection_mode": "optical",
                    "max_depth_m": 20.0,
                    "min_depth_m": 0.05,
                    "max_anchors": 1,
                    "publish_debug_image": True,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="semantic_anchor_detection",
            executable="anchor_gate_node",
            name="anchor_gate_node",
            output="screen",
            condition=IfCondition(gate_enabled),
            parameters=[
                {
                    "input_topic": "/raw_semantic_anchors",
                    "output_topic": "/filtered_semantic_anchors",
                    "experiment_config": eff_exp_cfg,
                    "mode": anchor_gate_mode,
                    "target_class": "tire",
                    "min_confidence": 0.25,
                    "max_prior_error_warn_m": 1.5,
                    "max_prior_error_reject_m": 6.0,
                    "require_tf_ready": False,
                    "require_localization_ready": False,
                    "run_id": run_id,
                    "metrics_dir": metrics_dir,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="semantic_anchor_detection",
            executable="prior_anchor_node",
            name="prior_anchor_node",
            output="screen",
            condition=IfCondition(is_prior),
            parameters=[
                {
                    "experiment_config": eff_exp_cfg,
                    "publish_rate_hz": 5.0,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="inspection_manager",
            executable="tire_search_scan_node",
            name="tire_search_scan_node",
            output="screen",
            condition=IfCondition(search_scan_enabled),
            parameters=[
                {
                    "enabled": True,
                    "target_class": "tire",
                    "experiment_config": eff_exp_cfg,
                    "min_anchor_confidence": 0.25,
                    "max_search_time_s": search_max_time_s,
                    "angular_speed": 0.35,
                    "linear_speed": 0.0,
                    "spin_duration_s": 15.0,
                    "mode": search_mode,
                    "patrol_linear_speed": 0.25,
                    "patrol_duration_s": 6.0,
                    "patrol_num_cycles": 3,
                    "anchor_stable_seconds": 1.0,
                    "publish_rate_hz": 10.0,
                    "stop_on_anchor": True,
                    "anchor_topic": anchor_consumer_topic,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="inspection_planner",
            executable="observation_viewpoint_generator",
            name="observation_viewpoint_generator",
            output="screen",
            condition=IfCondition(use_observation_vp),
            parameters=[
                {
                    "experiment_config": eff_exp_cfg,
                    "map_yaml": eff_map,
                    "anchor_topic": anchor_consumer_topic,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="inspection_planner",
            executable="initial_viewpoint_generator",
            name="initial_viewpoint_generator",
            output="screen",
            condition=UnlessCondition(use_observation_vp),
            parameters=[
                {
                    "viewpoint_templates": viewpoints,
                    "sensor_topics": sensors,
                    "anchor_topic": anchor_consumer_topic,
                    "use_sim_time": True,
                }
            ],
        ),
        Node(
            package="inspection_manager",
            executable="task_manager_node",
            name="task_manager_node",
            output="screen",
            parameters=[
                {
                    "experiment_config": eff_exp_cfg,
                    "inspection_items": eff_insp_items,
                    "evidence_thresholds": evidence,
                    "sensor_topics": sensors,
                    "run_id": run_id,
                    "method": method,
                    "world": world,
                    "max_initial_goals": max_initial_goals,
                    "wait_for_search_scan_gate": PythonExpression([
                        "'", enable_search_scan, "' == 'true' and '", anchor_mode, "' == 'yolo_depth'"
                    ]),
                    "anchor_topic": anchor_consumer_topic,
                    "map_yaml_path": map_yaml_path,
                    "use_sim_time": True,
                },
            ],
        ),
    ])
