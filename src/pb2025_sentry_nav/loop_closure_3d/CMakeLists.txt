cmake_minimum_required(VERSION 3.10)
project(loop_closure_3d)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(small_gicp REQUIRED)
find_package(GTSAM REQUIRED)

set(dependencies
  rclcpp
  rclcpp_components
  std_msgs
  std_srvs
  sensor_msgs
  nav_msgs
  nav2_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_eigen
)

# Pure C++ Stage 3 2D slew-limited TF & 2D OccupancyGrid re-rasterizer (no ROS dependency)
add_library(stage3_tf_and_map SHARED
  src/stage3_tf_and_map.cpp
)
target_include_directories(stage3_tf_and_map
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(stage3_tf_and_map
  SYSTEM PUBLIC
    ${EIGEN3_INCLUDE_DIRS}
)

# Pure C++ GTSAM iSAM2 pose graph optimizer library (unit-testable without ROS)
add_library(pose_graph_optimizer SHARED
  src/pose_graph_optimizer.cpp
)
target_include_directories(pose_graph_optimizer
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(pose_graph_optimizer
  SYSTEM PUBLIC
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${GTSAM_INCLUDE_DIR}
)
target_link_libraries(pose_graph_optimizer
  PUBLIC
    gtsam
    small_gicp::small_gicp
    OpenMP::OpenMP_CXX
    ${PCL_LIBRARIES}
)

# Loop closure ROS 2 component node library
add_library(loop_closure_node SHARED
  src/loop_closure_node.cpp
)
target_include_directories(loop_closure_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(loop_closure_node
  SYSTEM PRIVATE
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${GTSAM_INCLUDE_DIR}
)
ament_target_dependencies(loop_closure_node ${dependencies})
target_link_libraries(loop_closure_node
  pose_graph_optimizer
  stage3_tf_and_map
  small_gicp::small_gicp
  OpenMP::OpenMP_CXX
  ${PCL_LIBRARIES}
)

# Register as component
rclcpp_components_register_node(loop_closure_node
  PLUGIN "loop_closure_3d::LoopClosureNode"
  EXECUTABLE loop_closure_node_exe
)

# Install
install(TARGETS stage3_tf_and_map pose_graph_optimizer loop_closure_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pose_graph_optimizer
    test/test_pose_graph_optimizer.cpp
  )
  target_link_libraries(test_pose_graph_optimizer
    pose_graph_optimizer
  )
  target_include_directories(test_pose_graph_optimizer
    SYSTEM PRIVATE
      ${PCL_INCLUDE_DIRS}
      ${EIGEN3_INCLUDE_DIRS}
      ${GTSAM_INCLUDE_DIR}
  )

  ament_add_gtest(test_stage3_tf_and_map
    test/test_stage3_tf_and_map.cpp
  )
  target_link_libraries(test_stage3_tf_and_map
    stage3_tf_and_map
    pose_graph_optimizer
  )
  target_include_directories(test_stage3_tf_and_map
    SYSTEM PRIVATE
      ${PCL_INCLUDE_DIRS}
      ${EIGEN3_INCLUDE_DIRS}
      ${GTSAM_INCLUDE_DIR}
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(stage3_tf_and_map pose_graph_optimizer loop_closure_node)
ament_package()
