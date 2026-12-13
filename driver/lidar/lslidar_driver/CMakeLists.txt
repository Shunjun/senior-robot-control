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
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES ../LICENSE ../README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(beam_timing_test test/beam_timing_test.cpp)
  target_include_directories(beam_timing_test PRIVATE include)
  target_compile_features(beam_timing_test PRIVATE cxx_std_17)
  add_test(NAME beam_timing COMMAND beam_timing_test)
  add_executable(body_filter_test test/body_filter_test.cpp src/scan_builder.cpp)
  target_include_directories(body_filter_test PRIVATE include)
  target_compile_features(body_filter_test PRIVATE cxx_std_17)
  ament_target_dependencies(body_filter_test rclcpp sensor_msgs lslidar_msgs)
  add_test(NAME body_filter COMMAND body_filter_test)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME beam_timing_fixture COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/run_beam_fixture.py $<TARGET_FILE:beam_timing_test>)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(serial_reconnect test/test_serial_reconnect.py TIMEOUT 60)
  # //Compatible: Humble APPEND_ENV joins path entries with ':', not pytest options.
  set_tests_properties(serial_reconnect PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=186;ROS_LOCALHOST_ONLY=1;PYTEST_ADDOPTS=-c/dev/null")
endif()

ament_package()
