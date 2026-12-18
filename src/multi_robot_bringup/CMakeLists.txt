cmake_minimum_required(VERSION 3.16)
project(multi_robot_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})

ament_package()
