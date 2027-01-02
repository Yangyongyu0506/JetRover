cmake_minimum_required(VERSION 3.8)
project(ugv_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/wheel_rest_pose.py DESTINATION lib/${PROJECT_NAME} RENAME wheel_rest_pose)
ament_package()
