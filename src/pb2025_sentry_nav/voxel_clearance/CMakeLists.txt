cmake_minimum_required(VERSION 3.10)
project(voxel_clearance)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(PFA_ENABLE_AVX2 "Enable portable -mavx2 -mfma vectorization on x86_64" ON)
if(PFA_ENABLE_AVX2 AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag("-mavx2 -mfma" COMPILER_SUPPORTS_AVX2_FMA)
  if(COMPILER_SUPPORTS_AVX2_FMA)
    add_compile_options(-mavx2 -mfma)
    add_compile_definitions(EIGEN_MAX_ALIGN_BYTES=16 EIGEN_MAX_STATIC_ALIGN_BYTES=16 EIGEN_MALLOC_ALREADY_ALIGNED=1)
  endif()
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

add_library(voxel_clearance_core SHARED
  src/clearance_grid.cpp
  src/dynamic_obstacle_tracker.cpp
)
target_include_directories(voxel_clearance_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(voxel_clearance_component SHARED
  src/voxel_clearance_node.cpp
)
target_include_directories(voxel_clearance_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(voxel_clearance_component
  voxel_clearance_core
  ${PCL_LIBRARIES}
)
ament_target_dependencies(voxel_clearance_component
  rclcpp
  rclcpp_components
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  pcl_conversions
)
rclcpp_components_register_node(voxel_clearance_component
  PLUGIN "voxel_clearance::VoxelClearanceNode"
  EXECUTABLE voxel_clearance_node
)

add_executable(lifter_pose_tf_node
  src/lifter_pose_tf_node.cpp
)
target_include_directories(lifter_pose_tf_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(lifter_pose_tf_node
  rclcpp
  sensor_msgs
  std_msgs
)

install(TARGETS voxel_clearance_core voxel_clearance_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS voxel_clearance_node lifter_pose_tf_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_clearance_grid
    test/test_clearance_grid.cpp
  )
  target_link_libraries(test_clearance_grid
    voxel_clearance_core
  )
  ament_add_gtest(test_pose_sync
    test/test_pose_sync.cpp
  )
  target_include_directories(test_pose_sync PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  ament_target_dependencies(test_pose_sync
    tf2_ros
  )
  ament_add_gtest(test_lifter_height_mapper
    test/test_lifter_height_mapper.cpp
  )
  target_include_directories(test_lifter_height_mapper PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  ament_add_gtest(test_dynamic_obstacle_tracker
    test/test_dynamic_obstacle_tracker.cpp
  )
  target_link_libraries(test_dynamic_obstacle_tracker
    voxel_clearance_core
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(voxel_clearance_core)
ament_package()
