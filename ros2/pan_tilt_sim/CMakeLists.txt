cmake_minimum_required(VERSION 3.8)
project(pan_tilt_sim)

find_package(ament_cmake REQUIRED)
install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})
ament_package()
