cmake_minimum_required(VERSION 3.10)
project(tunnel_align)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/CrossTunnel.action"
  DEPENDENCIES nav_msgs builtin_interfaces action_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(tunnel_align_core SHARED
  src/tunnel_geometry.cpp
)
target_include_directories(tunnel_align_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(tunnel_align_supervisor_node
  src/tunnel_align_supervisor_node.cpp
)
target_link_libraries(tunnel_align_supervisor_node
  tunnel_align_core
  "${cpp_typesupport_target}"
)
ament_target_dependencies(tunnel_align_supervisor_node
  rclcpp
  rclcpp_action
  std_msgs
  example_interfaces
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(sim_cboard_emulator_node
  src/sim_cboard_emulator_node.cpp
)
target_link_libraries(sim_cboard_emulator_node tunnel_align_core)
ament_target_dependencies(sim_cboard_emulator_node
  rclcpp
  std_msgs
  example_interfaces
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(tunnel_mask_publisher_node
  src/tunnel_mask_publisher_node.cpp
)
ament_target_dependencies(tunnel_mask_publisher_node
  rclcpp
  nav_msgs
)

# Nav2 BehaviorTree.CPP v3 plugin: IsTunnelAhead condition node
add_library(tunnel_align_is_tunnel_ahead_bt_node SHARED
  src/bt_is_tunnel_ahead_condition.cpp
)
target_compile_definitions(tunnel_align_is_tunnel_ahead_bt_node PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(tunnel_align_is_tunnel_ahead_bt_node
  rclcpp
  geometry_msgs
  nav_msgs
  behaviortree_cpp_v3
)

# Nav2 BehaviorTree.CPP v3 plugin: CrossTunnel action node
add_library(tunnel_align_cross_tunnel_bt_node SHARED
  src/bt_cross_tunnel_action.cpp
)
target_compile_definitions(tunnel_align_cross_tunnel_bt_node PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(tunnel_align_cross_tunnel_bt_node
  "${cpp_typesupport_target}"
)
ament_target_dependencies(tunnel_align_cross_tunnel_bt_node
  rclcpp
  rclcpp_action
  nav_msgs
  nav2_behavior_tree
  behaviortree_cpp_v3
)

# Nav2 BehaviorTree.CPP v3 plugin: TrimUnsafeGoalPath sync action node
add_library(tunnel_align_trim_unsafe_goal_path_bt_node SHARED
  src/bt_trim_unsafe_goal_path_action.cpp
)
target_compile_definitions(tunnel_align_trim_unsafe_goal_path_bt_node PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(tunnel_align_trim_unsafe_goal_path_bt_node
  tunnel_align_core
)
ament_target_dependencies(tunnel_align_trim_unsafe_goal_path_bt_node
  rclcpp
  geometry_msgs
  nav_msgs
  nav2_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  behaviortree_cpp_v3
)

# Nav2 BehaviorTree.CPP v3 plugin: ClampGoalToCostmap sync action node
add_library(tunnel_align_clamp_goal_to_costmap_bt_node SHARED
  src/bt_clamp_goal_to_costmap_action.cpp
)
target_compile_definitions(tunnel_align_clamp_goal_to_costmap_bt_node PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(tunnel_align_clamp_goal_to_costmap_bt_node
  tunnel_align_core
)
ament_target_dependencies(tunnel_align_clamp_goal_to_costmap_bt_node
  rclcpp
  geometry_msgs
  nav2_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  behaviortree_cpp_v3
)

install(TARGETS tunnel_align_core
  EXPORT export_tunnel_align_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  tunnel_align_is_tunnel_ahead_bt_node
  tunnel_align_cross_tunnel_bt_node
  tunnel_align_trim_unsafe_goal_path_bt_node
  tunnel_align_clamp_goal_to_costmap_bt_node
  tunnel_align_supervisor_node
  sim_cboard_emulator_node
  tunnel_mask_publisher_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY behavior_trees config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tunnel_geometry test/test_tunnel_geometry.cpp)
  if(TARGET test_tunnel_geometry)
    target_link_libraries(test_tunnel_geometry tunnel_align_core)
  endif()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_export_targets(export_tunnel_align_core HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(
  tunnel_align_core
  tunnel_align_is_tunnel_ahead_bt_node
  tunnel_align_cross_tunnel_bt_node
  tunnel_align_trim_unsafe_goal_path_bt_node
  tunnel_align_clamp_goal_to_costmap_bt_node
)
ament_package()
