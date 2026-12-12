cmake_minimum_required(VERSION 3.10)
project(small_gicp_relocalization)

## Use C++17 (matches ROS 2 Humble & GTSAM 4.2)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(PFA_ENABLE_AVX2 "Enable portable -mavx2 -mfma vectorization on x86_64" ON)
set(PFA_AVX2_FLAGS "")
if(PFA_ENABLE_AVX2 AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag("-mavx2 -mfma" COMPILER_SUPPORTS_AVX2_FMA)
  if(COMPILER_SUPPORTS_AVX2_FMA)
    set(PFA_AVX2_FLAGS -mavx2 -mfma)
  endif()
endif()

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(small_gicp REQUIRED)
find_package(GTSAM REQUIRED)
find_package(GTSAM_UNSTABLE REQUIRED)
find_package(TBB QUIET)
ament_auto_find_build_dependencies()

###########
## Build ##
###########

# Pure C++ GTSAM fixed-lag localization smoother (unit-testable without ROS)
add_library(localization_smoother SHARED
  src/localization_smoother.cpp
)
target_include_directories(localization_smoother
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(localization_smoother
  SYSTEM PUBLIC
    ${EIGEN3_INCLUDE_DIRS}
    ${GTSAM_INCLUDE_DIR}
    ${GTSAM_UNSTABLE_INCLUDE_DIR}
)
target_link_libraries(localization_smoother
  PUBLIC
    gtsam
    gtsam_unstable
)
if(TBB_FOUND)
  target_compile_definitions(localization_smoother PRIVATE PFA_HAVE_TBB_GLOBAL_CONTROL)
  target_link_libraries(localization_smoother PRIVATE TBB::tbb)
endif()

# Pure C++ prior-map residual dynamic filter (unit-testable without ROS)
add_library(prior_map_dynamic_filter SHARED
  src/prior_map_dynamic_filter.cpp
)
target_include_directories(prior_map_dynamic_filter
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(prior_map_dynamic_filter
  SYSTEM PUBLIC
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
)
target_link_libraries(prior_map_dynamic_filter
  PUBLIC
    small_gicp::small_gicp
    OpenMP::OpenMP_CXX
    ${PCL_LIBRARIES}
)
if(PFA_AVX2_FLAGS)
  target_compile_options(prior_map_dynamic_filter PRIVATE ${PFA_AVX2_FLAGS})
  target_compile_definitions(prior_map_dynamic_filter PRIVATE
    EIGEN_MAX_ALIGN_BYTES=16 EIGEN_MAX_STATIC_ALIGN_BYTES=16 EIGEN_MALLOC_ALREADY_ALIGNED=1)
endif()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/small_gicp_relocalization.cpp
)
if(PFA_AVX2_FLAGS)
  target_compile_options(${PROJECT_NAME} PRIVATE ${PFA_AVX2_FLAGS})
  target_compile_definitions(${PROJECT_NAME} PRIVATE
    EIGEN_MAX_ALIGN_BYTES=16 EIGEN_MAX_STATIC_ALIGN_BYTES=16 EIGEN_MALLOC_ALREADY_ALIGNED=1)
endif()
target_include_directories(${PROJECT_NAME}
  SYSTEM PRIVATE
    ${GTSAM_INCLUDE_DIR}
    ${GTSAM_UNSTABLE_INCLUDE_DIR}
)
target_link_libraries(${PROJECT_NAME}
  localization_smoother
  prior_map_dynamic_filter
  OpenMP::OpenMP_CXX
  small_gicp::small_gicp
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
)

install(TARGETS localization_smoother prior_map_dynamic_filter
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_localization_smoother
    test/test_localization_smoother.cpp
  )
  target_link_libraries(test_localization_smoother
    localization_smoother
  )
  target_include_directories(test_localization_smoother
    SYSTEM PRIVATE
      ${EIGEN3_INCLUDE_DIRS}
      ${GTSAM_INCLUDE_DIR}
      ${GTSAM_UNSTABLE_INCLUDE_DIR}
  )

  ament_add_gtest(test_prior_map_dynamic_filter
    test/test_prior_map_dynamic_filter.cpp
  )
  target_link_libraries(test_prior_map_dynamic_filter
    prior_map_dynamic_filter
  )
  target_include_directories(test_prior_map_dynamic_filter
    SYSTEM PRIVATE
      ${EIGEN3_INCLUDE_DIRS}
      ${PCL_INCLUDE_DIRS}
  )

  ament_add_gtest(test_registration_throttle
    test/test_registration_throttle.cpp
  )
  target_include_directories(test_registration_throttle PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  ament_add_gtest(test_scan_window_buffer
    test/test_scan_window_buffer.cpp
  )
  target_include_directories(test_scan_window_buffer PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${PCL_INCLUDE_DIRS}
  )
  target_link_libraries(test_scan_window_buffer
    ${PCL_LIBRARIES}
  )

  ament_add_gtest(test_wheel_odom_integrator
    test/test_wheel_odom_integrator.cpp
  )
  target_include_directories(test_wheel_odom_integrator PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${EIGEN3_INCLUDE_DIRS}
  )

  ament_add_gtest(test_coarse_relocalizer
    test/test_coarse_relocalizer.cpp
  )
  target_include_directories(test_coarse_relocalizer PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${PCL_INCLUDE_DIRS}
  )
  target_link_libraries(test_coarse_relocalizer
    small_gicp::small_gicp
    OpenMP::OpenMP_CXX
    ${PCL_LIBRARIES}
  )
  if(PFA_AVX2_FLAGS)
    target_compile_options(test_coarse_relocalizer PRIVATE ${PFA_AVX2_FLAGS})
    target_compile_definitions(test_coarse_relocalizer PRIVATE
      EIGEN_MAX_ALIGN_BYTES=16 EIGEN_MAX_STATIC_ALIGN_BYTES=16 EIGEN_MALLOC_ALREADY_ALIGNED=1)
  endif()

  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_flake8
  )
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  launch
)
