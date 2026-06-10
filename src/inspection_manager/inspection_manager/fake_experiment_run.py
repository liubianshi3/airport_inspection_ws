from pathlib import Path

import cv2
import numpy as np

from inspection_manager.experiment_logger import ExperimentLogger, find_workspace_root


def make_demo_image(text, color):
    image = np.full((480, 640, 3), (42, 43, 43), dtype=np.uint8)
    cv2.rectangle(image, (220, 210), (410, 285), color, -1)
    cv2.putText(image, text, (40, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (245, 245, 245), 2)
    return image


def main():
    workspace = find_workspace_root()
    run_id = "fake_run_logger_smoke"
    logger = ExperimentLogger(run_id=run_id, workspace_root=workspace)
    config_dir = workspace / "src" / "airport_inspection_bringup" / "config"
    logger.save_config_snapshot([
        config_dir / "inspection_items.yaml",
        config_dir / "evidence_threshold.yaml",
        config_dir / "viewpoint_templates.yaml",
        config_dir / "experiment_config.yaml",
        config_dir / "sensor_topics.yaml",
    ])
    logger.log_system_status("START", current_action="fake_run", message="fake run started")
    before_image = make_demo_image("before reacquisition", (0, 180, 255))
    after_image = make_demo_image("after reacquisition", (0, 255, 120))
    raw_before = logger.save_image(
        before_image,
        "goal_001",
        "wheel_chock",
        "chock_visible",
        "before",
        image_type="raw",
    )
    logger.save_image(
        before_image,
        "goal_001",
        "wheel_chock",
        "chock_visible",
        "before",
        image_type="debug_bbox",
        bbox=(220, 210, 190, 75),
        score=0.62,
    )
    logger.save_image(
        before_image,
        "goal_001",
        "wheel_chock",
        "chock_visible",
        "before",
        image_type="before_reacquisition",
    )
    raw_after = logger.save_image(
        after_image,
        "reacq_001",
        "wheel_chock",
        "chock_visible",
        "after",
        image_type="raw",
    )
    logger.save_image(
        after_image,
        "reacq_001",
        "wheel_chock",
        "chock_visible",
        "after",
        image_type="debug_bbox",
        bbox=(215, 205, 205, 88),
        score=0.88,
    )
    logger.save_image(
        after_image,
        "reacq_001",
        "wheel_chock",
        "chock_visible",
        "after",
        image_type="after_reacquisition",
    )
    logger.log_navigation_result(
        goal_id="goal_001",
        goal_type="initial",
        target_x=0.6,
        target_y=0.0,
        target_yaw=0.0,
        arrived_x=0.58,
        arrived_y=0.01,
        arrived_yaw=0.02,
        position_error=0.022,
        yaw_error=0.02,
        navigation_success=True,
        navigation_time=1.25,
        path_length=0.61,
    )
    logger.log_navigation_result(
        goal_id="reacq_001",
        goal_type="reacquisition",
        target_x=1.2,
        target_y=-0.35,
        target_yaw=0.4,
        arrived_x=1.18,
        arrived_y=-0.33,
        arrived_yaw=0.42,
        position_error=0.028,
        yaw_error=0.02,
        navigation_success=True,
        navigation_time=2.4,
        path_length=0.74,
    )
    logger.log_evidence_detail(
        scene_name="apron_basic",
        method_name="fake_logger_test",
        object_id="chock_front_01",
        object_class="wheel_chock",
        inspection_item="chock_visible",
        goal_id="goal_001",
        image_path=raw_before,
        is_reacquisition=False,
        q_total=0.62,
        visibility_score=0.8,
        scale_score=0.45,
        completeness_score=1.0,
        sharpness_score=0.9,
        exposure_score=0.7,
        angle_score=1.0,
        passed=False,
        failure_reason="target_too_small",
        before_or_after="before",
    )
    logger.log_evidence_detail(
        scene_name="apron_basic",
        method_name="fake_logger_test",
        object_id="chock_front_01",
        object_class="wheel_chock",
        inspection_item="chock_visible",
        goal_id="reacq_001",
        image_path=raw_after,
        is_reacquisition=True,
        q_total=0.88,
        visibility_score=0.9,
        scale_score=0.85,
        completeness_score=1.0,
        sharpness_score=0.9,
        exposure_score=0.8,
        angle_score=1.0,
        passed=True,
        failure_reason="",
        before_or_after="after",
    )
    logger.log_reacquisition_result(
        object_id="chock_front_01",
        object_class="wheel_chock",
        inspection_item="chock_visible",
        failure_reason="target_too_small",
        old_score=0.62,
        new_score=0.88,
        score_gain=0.26,
        reacquisition_goal_x=1.2,
        reacquisition_goal_y=-0.35,
        reacquisition_goal_yaw=0.4,
        reacquisition_success=True,
        num_attempts=1,
        motion_cost=0.74,
    )
    logger.log_system_status("FINISH", current_action="fake_run", message="fake run complete")
    summary = logger.generate_experiment_summary(
        scene_name="apron_basic",
        method_name="fake_logger_test",
        world_file=str(workspace / "src" / "airport_worlds" / "worlds" / "apron_basic.world"),
        map_file=str(workspace / "src" / "airport_worlds" / "maps" / "apron_map.yaml"),
        random_seed=0,
        total_time=3.65,
        travel_distance=1.35,
        report_complete=True,
    )
    print(f"FAKE_RUN_DIR={logger.run_dir}")
    print(f"SUMMARY={summary}")


if __name__ == "__main__":
    main()
