import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _launch_setup(context, *args, **kwargs):
    bringup_dir = get_package_share_directory("airport_inspection_bringup")
    airport_worlds_dir = get_package_share_directory("airport_worlds")
    ugv_gazebo_dir = get_package_share_directory("ugv_gazebo")

    world = LaunchConfiguration("world")
    method = LaunchConfiguration("method")
    run_id = LaunchConfiguration("run_id")
    max_initial_goals = LaunchConfiguration("max_initial_goals")
    anchor_mode = LaunchConfiguration("anchor_mode")
    model_path = LaunchConfiguration("model_path")
    experiment_config = LaunchConfiguration("experiment_config")
    inspection_items = LaunchConfiguration("inspection_items")
    enable_search_scan = LaunchConfiguration("enable_search_scan")
    search_mode = LaunchConfiguration("search_mode")
    search_max_time_s = LaunchConfiguration("search_max_time_s")
    anchor_gate_mode = LaunchConfiguration("anchor_gate_mode")
    sim_gui = LaunchConfiguration("sim_gui")
    nav_rviz = LaunchConfiguration("nav_rviz")

    map_path = os.path.join(airport_worlds_dir, "maps", "airport_visual_demo_nav_map.yaml")
    world_name = world.perform(context)

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, "launch", "airport_sim.launch.py")),
        launch_arguments={"world": world, "ugv_model": "ugv_rover", "gui": sim_gui}.items(),
    )

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ugv_gazebo_dir, "launch", "nav", "nav.launch.py")),
        launch_arguments={
            "use_localization": "amcl",
            "use_localplan": "dwa",
            "map": map_path,
            "use_rviz": nav_rviz,
        }.items(),
    )

    system_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, "launch", "inspection_system.launch.py")),
        launch_arguments={
            "world": world,
            "method": method,
            "run_id": run_id,
            "max_initial_goals": max_initial_goals,
            "anchor_mode": anchor_mode,
            "model_path": model_path,
            "experiment_config": experiment_config,
            "inspection_items": inspection_items,
            "enable_search_scan": enable_search_scan,
            "search_mode": search_mode,
            "search_max_time_s": search_max_time_s,
            "anchor_gate_mode": anchor_gate_mode,
            "map_yaml_path": map_path,
        }.items(),
    )

    return [
        LogInfo(msg=[
            "world = ", world, ", map = ", map_path,
        ]),
        sim_launch,
        TimerAction(period=4.0, actions=[nav_launch]),
        TimerAction(period=8.0, actions=[system_launch]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="apron_basic.world"),
        DeclareLaunchArgument("method", default_value="ours"),
        DeclareLaunchArgument("run_id", default_value="run_001"),
        DeclareLaunchArgument("max_initial_goals", default_value="0"),
        DeclareLaunchArgument("anchor_mode", default_value="truth"),
        DeclareLaunchArgument("model_path", default_value=""),
        DeclareLaunchArgument("experiment_config", default_value=""),
        DeclareLaunchArgument("inspection_items", default_value=""),
        DeclareLaunchArgument("enable_search_scan", default_value="true"),
        DeclareLaunchArgument("search_mode", default_value="nav_patrol"),
        DeclareLaunchArgument("search_max_time_s", default_value="60.0"),
        DeclareLaunchArgument("anchor_gate_mode", default_value="prior_corrected_yolo"),
        DeclareLaunchArgument("sim_gui", default_value="false"),
        DeclareLaunchArgument("nav_rviz", default_value="false"),
        OpaqueFunction(function=_launch_setup),
    ])
