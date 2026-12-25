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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import (
    IfCondition,
    LaunchConfigurationEquals,
    LaunchConfigurationNotEquals,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import ReplaceString, RewrittenYaml


def _navigation_ld_library_path():
    """Keep vendor camera libraries from overriding the system libusb.

    The MVS SDK ships an old libusb-1.0.so.0 without libusb_set_option.  PCL's
    libpcl_io requires that symbol, so Point-LIO exits with status 127 when the
    MVS directories precede the system libraries in LD_LIBRARY_PATH.
    """
    mvs_library_dirs = {
        "/opt/MVS/lib",
        "/opt/MVS/lib/32",
        "/opt/MVS/lib/64",
    }
    entries = os.environ.get("LD_LIBRARY_PATH", "").split(os.pathsep)
    return os.pathsep.join(
        entry for entry in entries if entry and os.path.normpath(entry) not in mvs_library_dirs
    )


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    voxel_clearance_dir = get_package_share_directory("voxel_clearance")
    tunnel_align_dir = get_package_share_directory("tunnel_align")
    loop_closure_dir = get_package_share_directory("loop_closure_3d")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    enable_nav = LaunchConfiguration("enable_nav")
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
    use_sim_cboard_emulator = LaunchConfiguration("use_sim_cboard_emulator")
    tunnel_align_params_file = LaunchConfiguration("tunnel_align_params_file")
    tunnel_align_nav2_override_file = LaunchConfiguration(
        "tunnel_align_nav2_override_file"
    )
    slam_mapping_override_file = LaunchConfiguration("slam_mapping_override_file")
    tunnel_mask_yaml = LaunchConfiguration("tunnel_mask_yaml")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    enable_smoother = LaunchConfiguration("enable_smoother")
    enable_waypoint_follower = LaunchConfiguration("enable_waypoint_follower")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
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

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {"use_sim_time": use_sim_time, "yaml_filename": map_yaml_file}

    # Only it applies when `namespace` is not empty.
    # '<robot_namespace>' keyword shall be replaced by 'namespace' launch argument
    # in config file 'nav2_multirobot_params.yaml' as a default & example.
    # User defined config file should contain '<robot_namespace>' keyword for the replacements.
    params_file = ReplaceString(
        source_file=params_file,
        replacements={"<robot_namespace>": ("")},
        condition=LaunchConfigurationEquals("namespace", ""),
    )

    params_file = ReplaceString(
        source_file=params_file,
        replacements={"<robot_namespace>": ("/", namespace)},
        condition=LaunchConfigurationNotEquals("namespace", ""),
    )

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    active_nav2_tunnel_override_file = PythonExpression(
        [
            "'",
            tunnel_align_nav2_override_file,
            "' if '",
            use_tunnel_align,
            "'.lower() == 'true' else '",
            os.path.join(tunnel_align_dir, "config", "empty_override.yaml"),
            "'",
        ]
    )

    configured_nav2_tunnel_override = ParameterFile(
        RewrittenYaml(
            source_file=active_nav2_tunnel_override_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    active_slam_mapping_override_file = PythonExpression(
        [
            "'",
            slam_mapping_override_file,
            "' if '",
            slam,
            "'.lower() == 'true' else '",
            os.path.join(bringup_dir, "config", "empty_override.yaml"),
            "'",
        ]
    )

    active_mapping_cloud_topic = PythonExpression(
        [
            "'mapping_cloud' if '",
            use_voxel_clearance,
            "'.lower() == 'true' else 'terrain_map_ext'",
        ]
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )

    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    navigation_ld_library_path_envvar = SetEnvironmentVariable(
        "LD_LIBRARY_PATH", _navigation_ld_library_path()
    )

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace"
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam", default_value="False", description="Whether run a SLAM"
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map", description="Full path to map yaml file to load"
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file", description="Full path to prior PCD file to load"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        description=(
            "Full path to the ROS2 parameters file to use for all launched nodes; "
            "required, choose config/reality or config/simulation explicitly"
        ),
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

    declare_enable_nav_cmd = DeclareLaunchArgument(
        "enable_nav",
        default_value="True",
        description="Whether to start navigation",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )

    declare_auto_save_map_cmd = DeclareLaunchArgument(
        "auto_save_map",
        default_value="True",
        description="Whether to periodically save the SLAM map.",
    )

    workspace_root = os.path.normpath(
        os.path.join(bringup_dir, "..", "..", "..", "..")
    )
    src_map_simulation_dir = os.path.join(
        workspace_root, "src", "pb2025_sentry_nav", "pb2025_nav_bringup", "map", "simulation"
    )
    declare_auto_save_map_dir_cmd = DeclareLaunchArgument(
        "auto_save_map_dir",
        default_value=src_map_simulation_dir,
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

    default_isam2_pcd = os.path.join(
        workspace_root, "src", "pb2025_sentry_nav", "point_lio", "PCD", "scans_isam2.pcd"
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
        default_value=os.path.join(loop_closure_dir, "config", "loop_closure_params.yaml"),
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
        default_value=os.path.join(
            voxel_clearance_dir, "config", "voxel_clearance_params.yaml"
        ),
        description="Full path to the voxel_clearance parameters YAML file.",
    )

    declare_use_lifter_pose_tf_cmd = DeclareLaunchArgument(
        "use_lifter_pose_tf",
        default_value="False",
        description="Launch lifter_pose_tf_node on real robot to publish dynamic lifter_joint state from /lifter_state.",
    )

    declare_lifter_joint_states_topic_cmd = DeclareLaunchArgument(
        "lifter_joint_states_topic",
        default_value="lifter_joint_state",
        description="JointState output topic for lifter_pose_tf_node.",
    )

    declare_use_tunnel_align_cmd = DeclareLaunchArgument(
        "use_tunnel_align",
        default_value="False",
        description="Enable tunnel crossing support.",
    )

    declare_tunnel_mode_cmd = DeclareLaunchArgument(
        "tunnel_mode",
        default_value="supervisor",
        description="Tunnel crossing backend: 'supervisor' or 'controller'.",
    )

    declare_use_sim_cboard_emulator_cmd = DeclareLaunchArgument(
        "use_sim_cboard_emulator",
        default_value="False",
        description="Launch sim_cboard_emulator (Gazebo only; set False on real robot with gimbal_bridge).",
    )

    declare_tunnel_align_params_file_cmd = DeclareLaunchArgument(
        "tunnel_align_params_file",
        default_value=os.path.join(
            tunnel_align_dir, "config", "tunnel_align_params.yaml"
        ),
        description="Full path to the tunnel_align parameters YAML file.",
    )

    declare_tunnel_align_nav2_override_file_cmd = DeclareLaunchArgument(
        "tunnel_align_nav2_override_file",
        default_value=os.path.join(
            tunnel_align_dir, "config", "nav2_tunnel_override_params.yaml"
        ),
        description="Optional Nav2/voxel_clearance override YAML applied only when use_tunnel_align:=True.",
    )

    declare_tunnel_mask_yaml_cmd = DeclareLaunchArgument(
        "tunnel_mask_yaml",
        default_value="",
        description="Optional painted tunnel mask YAML for prior-map mode (auto-discovers <map_stem>_tunnel_mask.yaml if empty).",
    )

    declare_slam_mapping_override_file_cmd = DeclareLaunchArgument(
        "slam_mapping_override_file",
        default_value=os.path.join(bringup_dir, "config", "empty_override.yaml"),
        description="Optional online SLAM mapping perception override YAML loaded only when slam:=True.",
    )

    # Specify the actions
    bringup_cmd_group = GroupAction(
        [
            PushRosNamespace(namespace=namespace),
            SetRemap("/tf", "tf"),
            SetRemap("/tf_static", "tf_static"),
            Node(
                condition=IfCondition(use_composition),
                name="nav2_container",
                package="rclcpp_components",
                executable="component_container_isolated",
                parameters=[
                    configured_params,
                    configured_nav2_tunnel_override,
                    {"autostart": autostart},
                ],
                arguments=["--ros-args", "--log-level", log_level],
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "slam_launch.py")
                ),
                condition=IfCondition(slam),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "use_composition": use_composition,
                    "container_name": "nav2_container",
                    "use_respawn": use_respawn,
                    "params_file": params_file,
                    "slam_mapping_override_file": active_slam_mapping_override_file,
                    "mapping_cloud_topic": active_mapping_cloud_topic,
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
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "localization_launch.py")
                ),
                condition=IfCondition(PythonExpression(["'", slam, "'.lower() != 'true'"])),
                launch_arguments={
                    "namespace": namespace,
                    "map": map_yaml_file,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "params_file": params_file,
                    "prior_pcd_file": prior_pcd_file,
                    "use_composition": use_composition,
                    "use_respawn": use_respawn,
                    "container_name": "nav2_container",
                    "log_level": log_level,
                }.items(),
            ),
            Node(
                package="tunnel_align",
                executable="tunnel_mask_publisher_node",
                name="tunnel_mask_publisher",
                output="screen",
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'",
                            slam,
                            "'.lower() != 'true' and '",
                            use_tunnel_align,
                            "'.lower() == 'true'",
                        ]
                    )
                ),
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "map_yaml": map_yaml_file,
                        "mask_yaml": tunnel_mask_yaml,
                        "topic": "tunnel_mask_map",
                        "frame_id": "map",
                    }
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "navigation_launch.py")
                ),
                condition=IfCondition(enable_nav),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "params_file": params_file,
                    "use_voxel_clearance": use_voxel_clearance,
                    "voxel_clearance_params_file": voxel_clearance_params_file,
                    "voxel_publish_free_cells_ext": use_isam2_loop_closure,
                    "voxel_prior_map_topic": PythonExpression(
                        ["'map' if '", slam, "'.lower() != 'true' else ''"]
                    ),
                    "enable_smoother": enable_smoother,
                    "enable_waypoint_follower": enable_waypoint_follower,
                    "use_lifter_pose_tf": use_lifter_pose_tf,
                    "lifter_joint_states_topic": lifter_joint_states_topic,
                    "use_tunnel_align": use_tunnel_align,
                    "tunnel_mode": tunnel_mode,
                    "use_sim_cboard_emulator": use_sim_cboard_emulator,
                    "tunnel_align_params_file": tunnel_align_params_file,
                    "tunnel_align_nav2_override_file": tunnel_align_nav2_override_file,
                    "slam_mapping_override_file": active_slam_mapping_override_file,
                    "use_composition": use_composition,
                    "use_respawn": use_respawn,
                    "container_name": "nav2_container",
                    "log_level": log_level,
                }.items(),
            ),
        ]
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)
    ld.add_action(navigation_ld_library_path_envvar)
    ld.add_action(SetEnvironmentVariable("OMP_WAIT_POLICY", "PASSIVE"))
    ld.add_action(SetEnvironmentVariable("GOMP_SPINCOUNT", "0"))

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_enable_smoother_cmd)
    ld.add_action(declare_enable_waypoint_follower_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_enable_nav_cmd)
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
    ld.add_action(declare_use_sim_cboard_emulator_cmd)
    ld.add_action(declare_tunnel_align_params_file_cmd)
    ld.add_action(declare_tunnel_align_nav2_override_file_cmd)
    ld.add_action(declare_slam_mapping_override_file_cmd)
    ld.add_action(declare_tunnel_mask_yaml_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(bringup_cmd_group)

    return ld
