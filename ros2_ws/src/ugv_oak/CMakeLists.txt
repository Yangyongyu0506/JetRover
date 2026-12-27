cmake_minimum_required(VERSION 3.8)
project(ugv_oak)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/check_oak.py
  scripts/capture_ld06.py
  scripts/fit_ld06.py
  scripts/record_board.py
  scripts/fit_board.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
