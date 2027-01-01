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
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    voxel_clearance_dir = get_package_share_directory("voxel_clearance")
    tunnel_align_dir = get_package_share_directory("tunnel_align")

    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    params_file = LaunchConfiguration("params_file")
    use_voxel_clearance = LaunchConfiguration("use_voxel_clearance")
    voxel_clearance_params_file = LaunchConfiguration("voxel_clearance_params_file")
    voxel_publish_free_cells_ext = LaunchConfiguration("voxel_publish_free_cells_ext")
    voxel_prior_map_topic = LaunchConfiguration("voxel_prior_map_topic")
    enable_smoother = LaunchConfiguration("enable_smoother")
    enable_waypoint_follower = LaunchConfiguration("enable_waypoint_follower")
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
    use_composition = LaunchConfiguration("use_composition")
    container_name = LaunchConfiguration("container_name")
    container_name_full = (namespace, "/", container_name)
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {"use_sim_time": use_sim_time, "autostart": autostart}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    configured_voxel_params = ParameterFile(
        RewrittenYaml(
            source_file=voxel_clearance_params_file,
            root_key=namespace,
            param_rewrites={"use_sim_time": use_sim_time},
            convert_types=True,
        ),
        allow_substs=True,
    )

    configured_tunnel_align_params = ParameterFile(
        RewrittenYaml(
            source_file=tunnel_align_params_file,
            root_key=namespace,
            param_rewrites={"use_sim_time": use_sim_time},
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

    configured_slam_mapping_override = ParameterFile(
        RewrittenYaml(
            source_file=slam_mapping_override_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )

    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "simulation", "nav2_params.yaml"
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
        default_value="False",
        description="Use composed bringup if True",
    )

    declare_container_name_cmd = DeclareLaunchArgument(
        "container_name",
        default_value="nav2_container",
        description="the name of container that nodes will load in if use composition",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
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

    declare_voxel_publish_free_cells_ext_cmd = DeclareLaunchArgument(
        "voxel_publish_free_cells_ext",
        default_value="False",
        description="Include FREE ground cells on terrain_map_ext (needed only for loop_closure_3d).",
    )

    declare_voxel_prior_map_topic_cmd = DeclareLaunchArgument(
        "voxel_prior_map_topic",
        default_value="",
        description="Static prior map OccupancyGrid topic for voxel_clearance (empty in SLAM mode).",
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

    declare_use_lifter_pose_tf_cmd = DeclareLaunchArgument(
        "use_lifter_pose_tf",
        default_value="False",
        description="Launch lifter_pose_tf_node to publish dynamic lifter_joint state from /lifter_state (real robot only).",
    )

    declare_lifter_joint_states_topic_cmd = DeclareLaunchArgument(
        "lifter_joint_states_topic",
        default_value="lifter_joint_state",
        description="JointState output topic for lifter_pose_tf_node (use 'lifter_joint_state' with joint_state_publisher source_list, or 'joint_states' if standalone RSP).",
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

    declare_slam_mapping_override_file_cmd = DeclareLaunchArgument(
        "slam_mapping_override_file",
        default_value=os.path.join(bringup_dir, "config", "empty_override.yaml"),
        description="Optional online SLAM mapping perception override YAML (applied only to voxel_clearance).",
    )

    start_terrain_analysis_cmd = Node(
        condition=IfCondition(PythonExpression(["'", use_voxel_clearance, "'.lower() != 'true'"])),
        package="terrain_analysis",
        executable="terrainAnalysis",
        name="terrain_analysis",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[configured_params],
    )

    start_terrain_analysis_ext_cmd = Node(
        condition=IfCondition(PythonExpression(["'", use_voxel_clearance, "'.lower() != 'true'"])),
        package="terrain_analysis_ext",
        executable="terrainAnalysisExt",
        name="terrain_analysis_ext",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[configured_params],
    )

    # Keep voxel_clearance in its own process so its high-bandwidth raw LiDAR subscription
    # (velodyne_points ~550 KB @ 10 Hz) gets an isolated FastDDS DomainParticipant instead of
    # contending with nav2_container's shared socket/SHM receiver thread.
    start_voxel_clearance_cmd = Node(
        condition=IfCondition(use_voxel_clearance),
        package="voxel_clearance",
        executable="voxel_clearance_node",
        name="voxel_clearance",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[
            configured_voxel_params,
            configured_nav2_tunnel_override,
            configured_slam_mapping_override,
            {
                "use_sim_time": use_sim_time,
                "publish_free_cells_ext": ParameterValue(
                    voxel_publish_free_cells_ext, value_type=bool
                ),
                "prior_map_topic": voxel_prior_map_topic,
            },
        ],
    )

    start_lifter_pose_tf_cmd = Node(
        condition=IfCondition(use_lifter_pose_tf),
        package="voxel_clearance",
        executable="lifter_pose_tf_node",
        name="lifter_pose_tf",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "joint_states_topic": lifter_joint_states_topic,
            }
        ],
    )

    start_tunnel_align_supervisor_cmd = Node(
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_tunnel_align,
                    "'.lower() == 'true' and '",
                    tunnel_mode,
                    "'.lower() != 'controller'",
                ]
            )
        ),
        package="tunnel_align",
        executable="tunnel_align_supervisor_node",
        name="tunnel_align_supervisor",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[configured_tunnel_align_params, {"use_sim_time": use_sim_time}],
    )

    start_sim_cboard_emulator_cmd = Node(
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_tunnel_align,
                    "'.lower() == 'true' and '",
                    use_sim_cboard_emulator,
                    "'.lower() == 'true'",
                ]
            )
        ),
        package="tunnel_align",
        executable="sim_cboard_emulator_node",
        name="sim_cboard_emulator",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[configured_tunnel_align_params, {"use_sim_time": use_sim_time}],
    )

    def _build_nav_servers(context):
        use_comp = IfCondition(use_composition).evaluate(context)
        with_smoother = IfCondition(enable_smoother).evaluate(context)
        with_waypoint = IfCondition(enable_waypoint_follower).evaluate(context)

        active_lifecycle_nodes = [
            "controller_server",
            "planner_server",
            "behavior_server",
            "bt_navigator",
            "velocity_smoother",
        ]
        if with_smoother:
            active_lifecycle_nodes.insert(1, "smoother_server")
        if with_waypoint:
            active_lifecycle_nodes.insert(-1, "waypoint_follower")

        if not use_comp:
            actions = [
                Node(
                    package="fake_vel_transform",
                    executable="fake_vel_transform_node",
                    name="fake_vel_transform",
                    output="screen",
                    respawn=use_respawn,
                    respawn_delay=2.0,
                    parameters=[configured_params],
                    arguments=["--ros-args", "--log-level", log_level],
                ),
                Node(
                    package="nav2_controller",
                    executable="controller_server",
                    name="controller_server",
                    output="screen",
                    respawn=use_respawn,
                    respawn_delay=2.0,
                    parameters=[configured_params, configured_nav2_tunnel_override],
                    arguments=["--ros-args", "--log-level", log_level],
                    remappings=[("cmd_vel", "cmd_vel_controller")],
                ),
            ]
            if with_smoother:
                actions.append(
                    Node(
                        package="nav2_smoother",
                        executable="smoother_server",
                        name="smoother_server",
                        output="screen",
                        respawn=use_respawn,
                        respawn_delay=2.0,
                        parameters=[configured_params],
                        arguments=["--ros-args", "--log-level", log_level],
                    )
                )
            actions.extend(
                [
                    Node(
                        package="nav2_planner",
                        executable="planner_server",
                        name="planner_server",
                        output="screen",
                        respawn=use_respawn,
                        respawn_delay=2.0,
                        parameters=[
                            configured_params,
                            configured_nav2_tunnel_override,
                            configured_slam_mapping_override,
                        ],
                        arguments=["--ros-args", "--log-level", log_level],
                    ),
                    Node(
                        package="nav2_behaviors",
                        executable="behavior_server",
                        name="behavior_server",
                        output="screen",
                        respawn=use_respawn,
                        respawn_delay=2.0,
                        parameters=[configured_params],
                        arguments=["--ros-args", "--log-level", log_level],
                        # Route recovery behaviors through velocity_smoother so velocity_smoother's 30 Hz
                        # post-stop zero tail (velocity_timeout=1.0s) never fights behavior_server on cmd_vel_nav2_result.
                        remappings=[("cmd_vel", "cmd_vel_controller")],
                    ),
                    Node(
                        package="nav2_bt_navigator",
                        executable="bt_navigator",
                        name="bt_navigator",
                        output="screen",
                        respawn=use_respawn,
                        respawn_delay=2.0,
                        parameters=[configured_params, configured_nav2_tunnel_override],
                        arguments=["--ros-args", "--log-level", log_level],
                    ),
                ]
            )
            if with_waypoint:
                actions.append(
                    Node(
                        package="nav2_waypoint_follower",
                        executable="waypoint_follower",
                        name="waypoint_follower",
                        output="screen",
                        respawn=use_respawn,
                        respawn_delay=2.0,
                        parameters=[configured_params],
                        arguments=["--ros-args", "--log-level", log_level],
                    )
                )
            actions.extend(
                [
                    Node(
                        package="nav2_velocity_smoother",
                        executable="velocity_smoother",
                        name="velocity_smoother",
                        output="screen",
                        respawn=use_respawn,
                        respawn_delay=2.0,
                        parameters=[configured_params, configured_nav2_tunnel_override],
                        arguments=["--ros-args", "--log-level", log_level],
                        remappings=[
                            ("cmd_vel", "cmd_vel_controller"),
                            ("cmd_vel_smoothed", "cmd_vel_nav2_result"),
                        ],
                    ),
                    Node(
                        package="nav2_lifecycle_manager",
                        executable="lifecycle_manager",
                        name="lifecycle_manager_navigation",
                        output="screen",
                        arguments=["--ros-args", "--log-level", log_level],
                        parameters=[
                            {"use_sim_time": use_sim_time},
                            {"autostart": autostart},
                            {"node_names": active_lifecycle_nodes},
                        ],
                    ),
                ]
            )
            return [GroupAction(actions=actions)]

        composable_nodes = [
            ComposableNode(
                package="fake_vel_transform",
                plugin="fake_vel_transform::FakeVelTransform",
                name="fake_vel_transform",
                parameters=[configured_params],
                extra_arguments=[{"use_intra_process_comms": True}],
            ),
            ComposableNode(
                package="nav2_controller",
                plugin="nav2_controller::ControllerServer",
                name="controller_server",
                parameters=[configured_params, configured_nav2_tunnel_override],
                remappings=[("cmd_vel", "cmd_vel_controller")],
            ),
        ]
        if with_smoother:
            composable_nodes.append(
                ComposableNode(
                    package="nav2_smoother",
                    plugin="nav2_smoother::SmootherServer",
                    name="smoother_server",
                    parameters=[configured_params],
                )
            )
        composable_nodes.extend(
            [
                ComposableNode(
                    package="nav2_planner",
                    plugin="nav2_planner::PlannerServer",
                    name="planner_server",
                    parameters=[
                        configured_params,
                        configured_nav2_tunnel_override,
                        configured_slam_mapping_override,
                    ],
                ),
                ComposableNode(
                    package="nav2_behaviors",
                    plugin="behavior_server::BehaviorServer",
                    name="behavior_server",
                    parameters=[configured_params],
                    # Route recovery behaviors through velocity_smoother so velocity_smoother's 30 Hz
                    # post-stop zero tail (velocity_timeout=1.0s) never fights behavior_server on cmd_vel_nav2_result.
                    remappings=[("cmd_vel", "cmd_vel_controller")],
                ),
                ComposableNode(
                    package="nav2_bt_navigator",
                    plugin="nav2_bt_navigator::BtNavigator",
                    name="bt_navigator",
                    parameters=[configured_params, configured_nav2_tunnel_override],
                ),
            ]
        )
        if with_waypoint:
            composable_nodes.append(
                ComposableNode(
                    package="nav2_waypoint_follower",
                    plugin="nav2_waypoint_follower::WaypointFollower",
                    name="waypoint_follower",
                    parameters=[configured_params],
                )
            )
        composable_nodes.extend(
            [
                ComposableNode(
                    package="nav2_velocity_smoother",
                    plugin="nav2_velocity_smoother::VelocitySmoother",
                    name="velocity_smoother",
                    parameters=[configured_params, configured_nav2_tunnel_override],
                    remappings=[
                        ("cmd_vel", "cmd_vel_controller"),
                        ("cmd_vel_smoothed", "cmd_vel_nav2_result"),
                    ],
                ),
                ComposableNode(
                    package="nav2_lifecycle_manager",
                    plugin="nav2_lifecycle_manager::LifecycleManager",
                    name="lifecycle_manager_navigation",
                    parameters=[
                        {
                            "use_sim_time": use_sim_time,
                            "autostart": autostart,
                            "node_names": active_lifecycle_nodes,
                        }
                    ],
                ),
            ]
        )
        return [
            LoadComposableNodes(
                target_container=container_name_full,
                composable_node_descriptions=composable_nodes,
            )
        ]

    start_nav_servers_cmd = OpaqueFunction(function=_build_nav_servers)

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_use_voxel_clearance_cmd)
    ld.add_action(declare_voxel_clearance_params_file_cmd)
    ld.add_action(declare_voxel_publish_free_cells_ext_cmd)
    ld.add_action(declare_voxel_prior_map_topic_cmd)
    ld.add_action(declare_enable_smoother_cmd)
    ld.add_action(declare_enable_waypoint_follower_cmd)
    ld.add_action(declare_use_lifter_pose_tf_cmd)
    ld.add_action(declare_lifter_joint_states_topic_cmd)
    ld.add_action(declare_use_tunnel_align_cmd)
    ld.add_action(declare_tunnel_mode_cmd)
    ld.add_action(declare_use_sim_cboard_emulator_cmd)
    ld.add_action(declare_tunnel_align_params_file_cmd)
    ld.add_action(declare_tunnel_align_nav2_override_file_cmd)
    ld.add_action(declare_slam_mapping_override_file_cmd)
    # Add the actions to launch all of the navigation nodes
    ld.add_action(start_terrain_analysis_cmd)
    ld.add_action(start_terrain_analysis_ext_cmd)
    ld.add_action(start_voxel_clearance_cmd)
    ld.add_action(start_lifter_pose_tf_cmd)
    ld.add_action(start_tunnel_align_supervisor_cmd)
    ld.add_action(start_sim_cboard_emulator_cmd)
    ld.add_action(start_nav_servers_cmd)

    return ld
