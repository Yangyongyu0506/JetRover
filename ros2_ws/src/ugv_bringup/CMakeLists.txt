cmake_minimum_required(VERSION 3.8)
project(ugv_bringup)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(tf2_ros REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_speaker test/test_speaker.py)
  ament_add_pytest_test(test_yaw_pi test/test_yaw_pi.py)
  ament_add_pytest_test(test_odom_interface test/test_odom_interface.py)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

include_directories(include)

add_library(ugv_bringup_cpp_base
  src/base_controller.cpp
)
target_include_directories(ugv_bringup_cpp_base PUBLIC include)
ament_target_dependencies(ugv_bringup_cpp_base
  rclcpp
  nlohmann_json
)
target_link_libraries(ugv_bringup_cpp_base Boost::system)

add_executable(serial_node src/serial_node.cpp)
target_include_directories(serial_node PUBLIC include)
target_link_libraries(serial_node ugv_bringup_cpp_base)
ament_target_dependencies(serial_node
  rclcpp
  rcl_interfaces
  ament_index_cpp
  diagnostic_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  nlohmann_json
  nav_msgs
)
target_link_libraries(serial_node Boost::system)

add_executable(odom_interface src/odom_interface.cpp)
ament_target_dependencies(odom_interface rclcpp rcl_interfaces geometry_msgs nav_msgs tf2_ros)

add_executable(joyparser_node src/joyparser_node.cpp)
ament_target_dependencies(joyparser_node
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
)

add_executable(sensordebug_node src/sensordebug_node.cpp)
ament_target_dependencies(sensordebug_node
  rclcpp
  sensor_msgs
  nlohmann_json
)

install(TARGETS
  ugv_bringup_cpp_base
  serial_node
  odom_interface
  joyparser_node
  sensordebug_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/speaker_node.py DESTINATION lib/${PROJECT_NAME} RENAME speaker_node)
install(PROGRAMS scripts/announce_ready.py DESTINATION lib/${PROJECT_NAME} RENAME announce_ready)
install(DIRECTORY sounds DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY urdf/ DESTINATION share/${PROJECT_NAME}/urdf)

ament_package()
