# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def _navigation_ld_library_path():
    """Remove MVS' incompatible libusb from navigation child processes."""
    mvs_library_dirs = {
        "/opt/MVS/lib",
        "/opt/MVS/lib/32",
        "/opt/MVS/lib/64",
    }
    entries = os.environ.get("LD_LIBRARY_PATH", "").split(os.pathsep)
    return os.pathsep.join(
        entry for entry in entries if entry and os.path.normpath(entry) not in mvs_library_dirs
    )


def _src_bringup_dir(bringup_dir):
    workspace_root = os.path.normpath(
        os.path.join(bringup_dir, "..", "..", "..", "..")
    )
    return os.path.join(
        workspace_root, "src", "pb2025_sentry_nav", "pb2025_nav_bringup"
    )


def _check_navigation_inputs(context):
    """Reject incomplete prior maps before starting the LiDAR or Nav2."""
    if not IfCondition(LaunchConfiguration("slam")).evaluate(context):
        map_path = LaunchConfiguration("map").perform(context)
        pcd_path = LaunchConfiguration("prior_pcd_file").perform(context)
        problems = []
        for label, path in (("map YAML", map_path), ("prior PCD", pcd_path)):
            if not os.path.isfile(path) or os.path.getsize(path) == 0:
                problems.append(f"Missing or empty {label}: {path}")

        if os.path.isfile(map_path) and os.path.getsize(map_path) > 0:
            try:
                with open(map_path, encoding="utf-8") as stream:
                    metadata = yaml.safe_load(stream)
                image = metadata.get("image") if isinstance(metadata, dict) else None
                if not isinstance(image, str) or not image.strip():
                    raise ValueError("map YAML requires a non-empty image field")
                image_path = os.path.join(os.path.dirname(map_path), image)
                if not os.path.isfile(image_path) or os.path.getsize(image_path) == 0:
                    problems.append(f"Missing or empty map image: {image_path}")
            except (OSError, ValueError, yaml.YAMLError) as exc:
                problems.append(f"Invalid map YAML {map_path}: {exc}")

        if problems:
            raise RuntimeError(
                "Real-robot prior navigation requires a matching YAML/image/PCD set.\n"
                + "\n".join(problems)
                + "\nAfter SLAM has stopped and saved scans.pcd, run from the workspace: "
                "bash tools/map/prepare_reality_map.sh <world> --copy "
                "(add --force only to replace an existing map)."
            )

    if not IfCondition(LaunchConfiguration("use_robot_state_pub")).evaluate(context):
        return [LogInfo(msg=(
            "use_robot_state_pub=False: an external robot state publisher must provide "
            "base_footprint/front_mid360/gimbal_yaw TF in this namespace. "
            "For standalone navigation, pass use_robot_state_pub:=True."
        ))]
    return []


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    voxel_clearance_dir = get_package_share_directory("voxel_clearance")
    tunnel_align_dir = get_package_share_directory("tunnel_align")
    gimbal_bridge_dir = get_package_share_directory("gimbal_bridge")
    loop_closure_dir = get_package_share_directory("loop_closure_3d")
    launch_dir = os.path.join(bringup_dir, "launch")
    src_bringup_dir = _src_bringup_dir(bringup_dir)
    src_map_reality_dir = os.path.join(src_bringup_dir, "map", "reality")
    src_pcd_reality_dir = os.path.join(src_bringup_dir, "pcd", "reality")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    robot_model = LaunchConfiguration("robot_model")
    slam = LaunchConfiguration("slam")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    use_voxel_clearance = LaunchConfiguration("use_voxel_clearance")
    voxel_clearance_params_file = LaunchConfiguration("voxel_clearance_params_file")
    use_lifter_pose_tf = LaunchConfiguration("use_lifter_pose_tf")
    lifter_joint_states_topic = LaunchConfiguration("lifter_joint_states_topic")
    use_tunnel_align = LaunchConfiguration("use_tunnel_align")
    tunnel_mode = LaunchConfiguration("tunnel_mode")
    tunnel_align_nav2_override_file = LaunchConfiguration(
        "tunnel_align_nav2_override_file"
    )
    tunnel_align_params_file = LaunchConfiguration("tunnel_align_params_file")
    tunnel_mask_yaml = LaunchConfiguration("tunnel_mask_yaml")
    use_gimbal_bridge = LaunchConfiguration("use_gimbal_bridge")
    gimbal_port = LaunchConfiguration("gimbal_port")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    enable_smoother = LaunchConfiguration("enable_smoother")
    enable_waypoint_follower = LaunchConfiguration("enable_waypoint_follower")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    rviz_fixed_frame = LaunchConfiguration("rviz_fixed_frame")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_livox_driver = LaunchConfiguration("use_livox_driver")
    use_rviz = LaunchConfiguration("use_rviz")
    auto_save_map = LaunchConfiguration("auto_save_map")
    auto_save_map_dir = LaunchConfiguration("auto_save_map_dir")
    auto_save_map_intervals = LaunchConfiguration("auto_save_map_intervals")
    auto_save_pcd = LaunchConfiguration("auto_save_pcd")
    auto_save_pcd_interval = LaunchConfiguration("auto_save_pcd_interval")
    use_isam2_loop_closure = LaunchConfiguration("use_isam2_loop_closure")
    isam2_publish_tf = LaunchConfiguration("isam2_publish_tf")
    isam2_params_file = LaunchConfiguration("isam2_params_file")
    isam2_output_pcd = LaunchConfiguration("isam2_output_pcd")
    isam2_open_loop_pcd = LaunchConfiguration("isam2_open_loop_pcd")
    isam2_trajectory_dump = LaunchConfiguration("isam2_trajectory_dump")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Whether run a SLAM. If True, it will disable small_gicp and send static tf (map->odom)",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="game",
        description="Select map/reality/<world>.yaml and pcd/reality/<world>.pcd; default game",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=[
            TextSubstitution(text=os.path.join(src_map_reality_dir, "")),
            world,
            TextSubstitution(text=".yaml"),
        ],
        description="Full path to map file to load",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(src_pcd_reality_dir, "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=PythonExpression(
            [
                "'",
                os.path.join(bringup_dir, "config", "reality", "nav2_params_new_sentry.yaml"),
                "' if '",
                robot_model,
                "' == 'new_sentry_robot' else '",
                os.path.join(bringup_dir, "config", "reality", "nav2_params.yaml"),
                "'",
            ]
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Whether to use composed bringup",
    )

    declare_enable_smoother_cmd = DeclareLaunchArgument(
        "enable_smoother",
        default_value="False",
        description="Launch optional nav2 smoother_server (disabled by default to save CPU/RAM).",
    )

    declare_enable_waypoint_follower_cmd = DeclareLaunchArgument(
        "enable_waypoint_follower",
        default_value="False",
        description="Launch optional nav2 waypoint_follower (disabled by default to save CPU/RAM).",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level",
        default_value="info",
        description="log level",
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        default_value="False",
        description=(
            "Start robot TF for standalone navigation. If False, an external robot "
            "state publisher must already provide base_footprint/front_mid360/gimbal_yaw."
        ),
    )

    declare_use_livox_driver_cmd = DeclareLaunchArgument(
        "use_livox_driver",
        default_value="True",
        description="Whether to start livox_ros_driver2. Set False when replaying a rosbag.",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_rviz_fixed_frame_cmd = DeclareLaunchArgument(
        "rviz_fixed_frame",
        default_value=PythonExpression(
            ["'odom' if '", slam, "'.lower() == 'true' else 'map'"]
        ),
        description="RViz fixed frame; defaults to odom for SLAM and map otherwise",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    declare_auto_save_map_cmd = DeclareLaunchArgument(
        "auto_save_map",
        default_value="True",
        description="Whether to periodically save the SLAM map.",
    )

    declare_auto_save_map_dir_cmd = DeclareLaunchArgument(
        "auto_save_map_dir",
        default_value=src_map_reality_dir,
        description="Directory where periodically saved maps are written.",
    )

    declare_auto_save_map_intervals_cmd = DeclareLaunchArgument(
        "auto_save_map_intervals",
        default_value="10,30,60,90,120,150,180,210,240,270,300",
        description="Comma-separated one-shot map save times in seconds.",
    )

    declare_auto_save_pcd_cmd = DeclareLaunchArgument(
        "auto_save_pcd",
        default_value="True",
        description="Whether point_lio periodically saves accumulated point clouds.",
    )

    declare_auto_save_pcd_interval_cmd = DeclareLaunchArgument(
        "auto_save_pcd_interval",
        default_value="300",
        description="Number of LiDAR frames between point_lio accumulated PCD snapshots.",
    )

    default_isam2_pcd = os.path.normpath(
        os.path.join(src_bringup_dir, "..", "point_lio", "PCD", "scans_isam2.pcd")
    )
    declare_use_isam2_loop_closure_cmd = DeclareLaunchArgument(
        "use_isam2_loop_closure",
        default_value="False",
        description="Run background GTSAM iSAM2 3D loop closure node during SLAM to export scans_isam2.pcd.",
    )
    declare_isam2_publish_tf_cmd = DeclareLaunchArgument(
        "isam2_publish_tf",
        default_value="False",
        description="Stage 3: publish slew-limited 2D map->odom TF & async re-rasterized 2D /map from loop_closure_3d.",
    )
    declare_isam2_params_file_cmd = DeclareLaunchArgument(
        "isam2_params_file",
        default_value=PythonExpression(
            [
                "'",
                os.path.join(loop_closure_dir, "config", "loop_closure_params_new_sentry_reality.yaml"),
                "' if '",
                robot_model,
                "' == 'new_sentry_robot' else '",
                os.path.join(loop_closure_dir, "config", "loop_closure_params.yaml"),
                "'",
            ]
        ),
        description="Full path to loop_closure_3d YAML parameter file.",
    )
    declare_isam2_output_pcd_cmd = DeclareLaunchArgument(
        "isam2_output_pcd",
        default_value=default_isam2_pcd,
        description="Destination path for iSAM2 closed-loop 3D PCD export.",
    )
    declare_isam2_open_loop_pcd_cmd = DeclareLaunchArgument(
        "isam2_open_loop_pcd",
        default_value="",
        description="Optional destination path for unoptimized open-loop keyframe PCD export.",
    )
    declare_isam2_trajectory_dump_cmd = DeclareLaunchArgument(
        "isam2_trajectory_dump",
        default_value="",
        description="Optional CSV path dumping open-loop vs iSAM2-optimized keyframe poses.",
    )

    declare_use_voxel_clearance_cmd = DeclareLaunchArgument(
        "use_voxel_clearance",
        default_value="False",
        description="Use 3D column-voxel slope-aware clearance node instead of terrain_analysis.",
    )

    declare_voxel_clearance_params_file_cmd = DeclareLaunchArgument(
        "voxel_clearance_params_file",
        default_value=PythonExpression(
            [
                "'",
                os.path.join(voxel_clearance_dir, "config", "voxel_clearance_params_new_sentry_reality.yaml"),
                "' if '",
                robot_model,
                "' == 'new_sentry_robot' else '",
                os.path.join(voxel_clearance_dir, "config", "voxel_clearance_params.yaml"),
                "'",
            ]
        ),
        description="Full path to the voxel_clearance parameters YAML file.",
    )

    declare_robot_model_cmd = DeclareLaunchArgument(
        "robot_model",
        default_value="pfa_sentry_robot",
        description="Robot model profile: 'pfa_sentry_robot' or 'new_sentry_robot' (lifting dual-LiDAR sentry).",
    )

    declare_use_lifter_pose_tf_cmd = DeclareLaunchArgument(
        "use_lifter_pose_tf",
        default_value=PythonExpression(
            ["'True' if '", robot_model, "' == 'new_sentry_robot' else 'False'"]
        ),
        description="Publish dynamic lifter_joint state from C-board /lifter_state for real lifting sentry.",
    )

    declare_lifter_joint_states_topic_cmd = DeclareLaunchArgument(
        "lifter_joint_states_topic",
        default_value=PythonExpression(
            ["'lifter_joint_state' if '", use_robot_state_pub, "'.lower() == 'true' else 'joint_states'"]
        ),
        description="JointState output topic for lifter_pose_tf_node (merges cleanly into joint_state_publisher when use_robot_state_pub:=True).",
    )

    declare_use_tunnel_align_cmd = DeclareLaunchArgument(
        "use_tunnel_align",
        default_value="False",
        description="Enable tunnel crossing support (stop-spin, yaw alignment, lifter control, centered traverse).",
    )

    declare_tunnel_mode_cmd = DeclareLaunchArgument(
        "tunnel_mode",
        default_value="supervisor",
        description="Tunnel crossing backend: 'supervisor' (legacy BT CrossTunnel node) or 'controller' (integrated inside OmniPidPursuitController).",
    )

    declare_tunnel_align_params_file_cmd = DeclareLaunchArgument(
        "tunnel_align_params_file",
        default_value=PythonExpression(
            [
                "'",
                os.path.join(tunnel_align_dir, "config", "tunnel_align_params_new_sentry_reality.yaml"),
                "' if '",
                robot_model,
                "' == 'new_sentry_robot' else '",
                os.path.join(tunnel_align_dir, "config", "tunnel_align_params.yaml"),
                "'",
            ]
        ),
        description="Full path to the tunnel_align parameters YAML file.",
    )

    declare_tunnel_align_nav2_override_file_cmd = DeclareLaunchArgument(
        "tunnel_align_nav2_override_file",
        default_value=PythonExpression(
            [
                "'",
                os.path.join(tunnel_align_dir, "config", "nav2_tunnel_controller_override_new_sentry_reality.yaml"),
                "' if ('",
                robot_model,
                "' == 'new_sentry_robot' and '",
                tunnel_mode,
                "'.lower() == 'controller') else ('",
                os.path.join(tunnel_align_dir, "config", "nav2_tunnel_override_new_sentry_reality.yaml"),
                "' if '",
                robot_model,
                "' == 'new_sentry_robot' else '",
                os.path.join(tunnel_align_dir, "config", "nav2_tunnel_override_params.yaml"),
                "')",
            ]
        ),
        description="Optional Nav2/voxel_clearance override YAML applied only when use_tunnel_align:=True.",
    )

    declare_tunnel_mask_yaml_cmd = DeclareLaunchArgument(
        "tunnel_mask_yaml",
        default_value="",
        description="Optional painted tunnel mask YAML for prior-map mode (auto-discovers <map_stem>_tunnel_mask.yaml if empty).",
    )

    slam_mapping_override_file = LaunchConfiguration("slam_mapping_override_file")
    declare_slam_mapping_override_file_cmd = DeclareLaunchArgument(
        "slam_mapping_override_file",
        default_value=PythonExpression(
            [
                "'",
                os.path.join(
                    bringup_dir, "config", "reality", "slam_mapping_override_new_sentry.yaml"
                ),
                "' if '",
                robot_model,
                "' == 'new_sentry_robot' else '",
                os.path.join(bringup_dir, "config", "empty_override.yaml"),
                "'",
            ]
        ),
        description="Optional online SLAM mapping perception override YAML loaded only when slam:=True.",
    )

    declare_use_gimbal_bridge_cmd = DeclareLaunchArgument(
        "use_gimbal_bridge",
        default_value="False",
        description="Launch gimbal_bridge serial interface to C-board (/cmd_vel, /lifter_cmd, /tunnel_align <-> /gimbal_state, /lifter_state).",
    )

    declare_gimbal_port_cmd = DeclareLaunchArgument(
        "gimbal_port",
        default_value="/dev/ttyACM0",
        description="Serial device path for gimbal_bridge.",
    )

    # Create our own temporary YAML files that include substitutions

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    navigation_ld_library_path_envvar = SetEnvironmentVariable(
        "LD_LIBRARY_PATH", _navigation_ld_library_path()
    )

    start_robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "robot_state_publisher_launch.py")
        ),
        # NOTE: This startup file is only used when the navigation module is standalone
        condition=IfCondition(use_robot_state_pub),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "robot_name": PythonExpression(
                [
                    "'new_sentry_robot_reality' if '",
                    robot_model,
                    "' == 'new_sentry_robot' else '",
                    robot_model,
                    "'",
                ]
            ),
        }.items(),
    )

    start_livox_ros_driver2_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_ros_driver2",
        output="screen",
        namespace=namespace,
        condition=IfCondition(use_livox_driver),
        parameters=[configured_params],
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
            "fixed_frame": rviz_fixed_frame,
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "use_voxel_clearance": use_voxel_clearance,
            "voxel_clearance_params_file": voxel_clearance_params_file,
            "use_lifter_pose_tf": use_lifter_pose_tf,
            "lifter_joint_states_topic": lifter_joint_states_topic,
            "use_tunnel_align": use_tunnel_align,
            "tunnel_mode": PythonExpression(
                [
                    "'controller' if ('",
                    robot_model,
                    "' == 'new_sentry_robot' and '",
                    tunnel_mode,
                    "'.lower() == 'controller') else 'supervisor'",
                ]
            ),
            "use_sim_cboard_emulator": "False",
            "tunnel_align_params_file": tunnel_align_params_file,
            "tunnel_align_nav2_override_file": tunnel_align_nav2_override_file,
            "slam_mapping_override_file": slam_mapping_override_file,
            "tunnel_mask_yaml": tunnel_mask_yaml,
            "autostart": autostart,
            "use_composition": use_composition,
            "enable_smoother": enable_smoother,
            "enable_waypoint_follower": enable_waypoint_follower,
            "use_respawn": use_respawn,
            "log_level": log_level,
            "auto_save_map": auto_save_map,
            "auto_save_map_dir": auto_save_map_dir,
            "auto_save_map_intervals": auto_save_map_intervals,
            "auto_save_pcd": auto_save_pcd,
            "auto_save_pcd_interval": auto_save_pcd_interval,
            "use_isam2_loop_closure": use_isam2_loop_closure,
            "isam2_publish_tf": isam2_publish_tf,
            "isam2_params_file": isam2_params_file,
            "isam2_output_pcd": isam2_output_pcd,
            "isam2_open_loop_pcd": isam2_open_loop_pcd,
            "isam2_trajectory_dump": isam2_trajectory_dump,
        }.items(),
    )

    start_gimbal_bridge_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gimbal_bridge_dir, "launch", "gimbal_bridge.launch.py")
        ),
        condition=IfCondition(use_gimbal_bridge),
        launch_arguments={
            "namespace": namespace,
            "port": gimbal_port,
        }.items(),
    )

    use_joy_teleop = LaunchConfiguration("use_joy_teleop")
    declare_use_joy_teleop_cmd = DeclareLaunchArgument(
        "use_joy_teleop",
        default_value="False",
        description="Whether to start USB joystick teleop (joy_node + pb_teleop_twist_joy_node).",
    )

    joy_teleop_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
        condition=IfCondition(use_joy_teleop),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "joy_config_file": params_file,
        }.items(),
    )

    ld = LaunchDescription()

    # PCL must resolve the system libusb, not the older copy bundled by MVS.
    ld.add_action(navigation_ld_library_path_envvar)
    # Prevent OpenMP threads (small_gicp / point_lio) from busy-spinning between callbacks.
    ld.add_action(SetEnvironmentVariable("OMP_WAIT_POLICY", "PASSIVE"))
    ld.add_action(SetEnvironmentVariable("GOMP_SPINCOUNT", "0"))

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_robot_model_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_enable_smoother_cmd)
    ld.add_action(declare_enable_waypoint_follower_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_rviz_fixed_frame_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_use_livox_driver_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_auto_save_map_cmd)
    ld.add_action(declare_auto_save_map_dir_cmd)
    ld.add_action(declare_auto_save_map_intervals_cmd)
    ld.add_action(declare_auto_save_pcd_cmd)
    ld.add_action(declare_auto_save_pcd_interval_cmd)
    ld.add_action(declare_use_isam2_loop_closure_cmd)
    ld.add_action(declare_isam2_publish_tf_cmd)
    ld.add_action(declare_isam2_params_file_cmd)
    ld.add_action(declare_isam2_output_pcd_cmd)
    ld.add_action(declare_isam2_open_loop_pcd_cmd)
    ld.add_action(declare_isam2_trajectory_dump_cmd)
    ld.add_action(declare_use_voxel_clearance_cmd)
    ld.add_action(declare_voxel_clearance_params_file_cmd)
    ld.add_action(declare_use_lifter_pose_tf_cmd)
    ld.add_action(declare_lifter_joint_states_topic_cmd)
    ld.add_action(declare_use_tunnel_align_cmd)
    ld.add_action(declare_tunnel_mode_cmd)
    ld.add_action(declare_tunnel_align_params_file_cmd)
    ld.add_action(declare_tunnel_align_nav2_override_file_cmd)
    ld.add_action(declare_slam_mapping_override_file_cmd)
    ld.add_action(declare_tunnel_mask_yaml_cmd)
    ld.add_action(declare_use_gimbal_bridge_cmd)
    ld.add_action(declare_gimbal_port_cmd)
    ld.add_action(declare_use_joy_teleop_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(OpaqueFunction(function=_check_navigation_inputs))
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(start_gimbal_bridge_cmd)
    ld.add_action(bringup_cmd)
    ld.add_action(joy_teleop_cmd)
    ld.add_action(rviz_cmd)

    return ld
