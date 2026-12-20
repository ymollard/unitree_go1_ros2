cmake_minimum_required(VERSION 3.8)
project(go1_moke_description)

find_package(ament_cmake REQUIRED)

# Data-only package: install the folders in share/go1_moke_description
install(DIRECTORY launch meshes rviz urdf DESTINATION share/${PROJECT_NAME})

ament_package()
