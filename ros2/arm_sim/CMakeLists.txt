cmake_minimum_required(VERSION 3.8)
project(arm_sim)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/move_check.py scripts/scene_check.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})
ament_package()
