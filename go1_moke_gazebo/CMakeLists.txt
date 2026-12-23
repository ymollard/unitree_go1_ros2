cmake_minimum_required(VERSION 3.8)
project(go1_moke_gazebo)

find_package(ament_cmake REQUIRED)

# Install the folders in share/go1_moke_gazebo and the Python node in lib/go1_moke_gazebo
install(DIRECTORY launch rviz urdf worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/go1_leg_animation.py scripts/go1_level_frame.py DESTINATION lib/${PROJECT_NAME})

ament_package()
