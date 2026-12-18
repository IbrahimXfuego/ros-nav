cmake_minimum_required(VERSION 3.16)
project(multi_robot_coordination)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/coordinate.py DESTINATION lib/${PROJECT_NAME} RENAME coordinate)
install(PROGRAMS scripts/evaluate.py DESTINATION lib/${PROJECT_NAME} RENAME evaluate)
ament_package()
