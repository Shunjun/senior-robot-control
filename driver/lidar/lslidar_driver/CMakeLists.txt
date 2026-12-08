cmake_minimum_required(VERSION 3.16)
project(lslidar_driver VERSION 5.1.1 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(lslidar_msgs REQUIRED)
find_package(Threads REQUIRED)

add_executable(lslidar_driver_node
  src/lslidar_driver_node.cpp
  src/serial_port.cpp
  src/n10plus_parser.cpp
  src/scan_builder.cpp)
target_compile_features(lslidar_driver_node PRIVATE cxx_std_17)
target_include_directories(lslidar_driver_node PRIVATE include)
target_compile_options(lslidar_driver_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(lslidar_driver_node rclcpp sensor_msgs lslidar_msgs)
target_link_libraries(lslidar_driver_node Threads::Threads)

install(TARGETS lslidar_driver_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES ../LICENSE ../README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(serial_reconnect test/test_serial_reconnect.py TIMEOUT 60)
  # //Compatible: Humble APPEND_ENV joins path entries with ':', not pytest options.
  set_tests_properties(serial_reconnect PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=186;ROS_LOCALHOST_ONLY=1;PYTEST_ADDOPTS=-c/dev/null")
endif()

ament_package()
