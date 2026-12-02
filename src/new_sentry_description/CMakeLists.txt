cmake_minimum_required(VERSION 3.8)
project(new_sentry_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes config sdf
  DESTINATION share/${PROJECT_NAME}
)

# Also expose meshes under models/new_sentry/meshes for Ignition Gazebo model:// URIs
install(DIRECTORY meshes
  DESTINATION share/${PROJECT_NAME}/models/new_sentry
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/gazebo.dsv.in")

ament_package()
