cmake_minimum_required(VERSION 3.8)
project(mars_lidar_sim)

find_package(ament_cmake REQUIRED)

# Install directories
install(DIRECTORY
  launch
  urdf
  worlds
  models
  meshes
  rviz
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
