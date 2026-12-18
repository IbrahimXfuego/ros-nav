cmake_minimum_required(VERSION 3.16)
project(multi_robot_exploration)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/explore.py DESTINATION lib/${PROJECT_NAME} RENAME explore)
install(PROGRAMS scripts/mapping_scan.py DESTINATION lib/${PROJECT_NAME} RENAME mapping_scan)
ament_package()
