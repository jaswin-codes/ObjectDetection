cmake_minimum_required(VERSION 3.8)
project(arm_sim)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/move_check.py scripts/scene_check.py scripts/move_to.py scripts/calibrate.py scripts/pick_place.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/arm_client.py scripts/block_vision.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})
ament_package()
