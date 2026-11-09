cmake_minimum_required(VERSION 3.8)
project(pan_tilt_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_module(../../follow_control.py)
install(FILES ../../latest_frame.py DESTINATION ${PYTHON_INSTALL_DIR})  # the macro above only allows one module per package
install(PROGRAMS scripts/detector_node.py scripts/controller_node.py scripts/measure_follow.py scripts/camera_node.py scripts/serial_node.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})
ament_package()
