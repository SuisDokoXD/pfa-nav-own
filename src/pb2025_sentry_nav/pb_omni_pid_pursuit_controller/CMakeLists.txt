cmake_minimum_required(VERSION 3.10)
project(pb_omni_pid_pursuit_controller)

option(PFA_ENABLE_AVX2 "Enable portable -mavx2 -mfma vectorization on x86_64" ON)
if(PFA_ENABLE_AVX2 AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag("-mavx2 -mfma" COMPILER_SUPPORTS_AVX2_FMA)
  if(COMPILER_SUPPORTS_AVX2_FMA)
    add_compile_options(-mavx2 -mfma)
    add_compile_definitions(EIGEN_MAX_ALIGN_BYTES=16 EIGEN_MAX_STATIC_ALIGN_BYTES=16 EIGEN_MALLOC_ALREADY_ALIGNED=1)
  endif()
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/omni_pid_pursuit_controller.cpp
  src/pid.cpp
  src/pursuit_geometry.cpp
  src/tunnel_perception_cache.cpp
  src/tunnel_assist_controller.cpp
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pursuit_geometry
    test/test_pursuit_geometry.cpp
    src/pursuit_geometry.cpp
  )
  target_include_directories(test_pursuit_geometry PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  ament_add_gtest(test_tunnel_assist_controller
    test/test_tunnel_assist_controller.cpp
  )
  target_link_libraries(test_tunnel_assist_controller ${PROJECT_NAME})
  target_include_directories(test_tunnel_assist_controller PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
endif()

pluginlib_export_plugin_description_file(nav2_core pb_omni_pid_pursuit_controller.xml)

ament_auto_package()
