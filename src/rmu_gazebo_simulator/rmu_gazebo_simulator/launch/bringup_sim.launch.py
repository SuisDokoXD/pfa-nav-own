import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context):
    pkg_simulator = get_package_share_directory("rmu_gazebo_simulator")

    selected_world = LaunchConfiguration("world").perform(context)
    robot_model = LaunchConfiguration("robot_model").perform(context)
    headless = LaunchConfiguration("headless").perform(context)
    enable_referee = LaunchConfiguration("enable_referee").perform(context).lower() == "true"

    world_sdf_path = os.path.join(
        pkg_simulator, "resource", "worlds", f"{selected_world}_world.sdf"
    )
    ign_config_path = os.path.join(pkg_simulator, "resource", "ign", "gui.config")

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_simulator, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world_sdf_path": world_sdf_path,
            "ign_config_path": ign_config_path,
            "headless": headless,
        }.items(),
    )

    spawn_robots_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_simulator, "launch", "spawn_robots.launch.py")
        ),
        launch_arguments={
            "world": selected_world,
            "robot_model": robot_model,
        }.items(),
    )

    actions = [gazebo_launch, spawn_robots_launch]
    if enable_referee:
        referee_system_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_simulator, "launch", "referee_system.launch.py")
            )
        )
        actions.append(referee_system_launch)

    return actions


def generate_launch_description():
    pkg_simulator = get_package_share_directory("rmu_gazebo_simulator")

    gz_world_path = os.path.join(pkg_simulator, "config", "gz_world.yaml")
    with open(gz_world_path) as file:
        config = yaml.safe_load(file)
        default_world = config.get("world")

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=default_world,
            description="World name (e.g. rmul_2026, rmuc_2026)",
        ),
        DeclareLaunchArgument(
            "robot_model",
            default_value="simulation_robot",
            description="Robot xmacro stem in pb2025_robot_description/resource/xmacro (e.g. simulation_robot, new_sentry_robot)",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="False",
            description="Run Ignition Gazebo server-only (-s) without 3D GUI window to free iGPU for RViz.",
        ),
        DeclareLaunchArgument(
            "enable_referee",
            default_value="True",
            description="Launch the 4-node referee_system stack (set False for lighter multi-car nav benchmarks).",
        ),
        OpaqueFunction(function=launch_setup),
    ])
