import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _launch_setup(context, *args, **kwargs):
    world_name = LaunchConfiguration("world").perform(context)
    ugv_model = LaunchConfiguration("ugv_model").perform(context)
    gui = LaunchConfiguration("gui")

    airport_worlds_dir = get_package_share_directory("airport_worlds")
    ugv_gazebo_dir = get_package_share_directory("ugv_gazebo")
    ugv_description_dir = get_package_share_directory("ugv_description")
    gazebo_ros_dir = get_package_share_directory("gazebo_ros")

    world_path = world_name
    if not os.path.isabs(world_path):
        world_path = os.path.join(airport_worlds_dir, "worlds", world_name)

    model_path = ":".join([
        "/usr/share/gazebo-11/models",
        os.path.join(airport_worlds_dir, "models"),
        os.path.dirname(ugv_description_dir),
        os.path.join(ugv_gazebo_dir, "models"),
        os.environ.get("GAZEBO_MODEL_PATH", ""),
    ])

    bringup_dir = os.path.join(ugv_gazebo_dir, "launch", "bringup")

    return [
        SetEnvironmentVariable("UGV_MODEL", ugv_model),
        SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros_dir, "launch", "gzserver.launch.py")),
            launch_arguments={"world": world_path}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros_dir, "launch", "gzclient.launch.py")),
            condition=IfCondition(gui),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup_dir, "robot_state_publisher.launch.py")),
            launch_arguments={"use_sim_time": "true"}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup_dir, "spawn_ugv.launch.py")),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="apron_basic.world"),
        DeclareLaunchArgument("ugv_model", default_value="ugv_rover"),
        DeclareLaunchArgument("gui", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
