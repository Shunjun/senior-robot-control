cmake_minimum_required(VERSION 3.18)
project(minimal_vehicle_humble LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(slam_toolbox 2.6.10 EXACT REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization thread)
find_package(OpenSSL REQUIRED)

add_subdirectory(.. stable_native EXCLUDE_FROM_ALL)

# //Compatible: Humble's ament export exposes the RViz target rather than
# all of the SDK libraries used by an executable derived from the async node.
set(sdk_library_dir "${slam_toolbox_DIR}/../../../lib")
find_library(sdk_async NAMES async_slam_toolbox PATHS "${sdk_library_dir}" NO_DEFAULT_PATH REQUIRED)
find_library(sdk_common NAMES toolbox_common PATHS "${sdk_library_dir}" NO_DEFAULT_PATH REQUIRED)
find_library(sdk_karto NAMES kartoSlamToolbox PATHS "${sdk_library_dir}" NO_DEFAULT_PATH REQUIRED)

add_executable(minimal_vehicle_humble stable_slam.cpp)
target_compile_features(minimal_vehicle_humble PRIVATE cxx_std_17)
set_target_properties(minimal_vehicle_humble PROPERTIES CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(minimal_vehicle_humble PRIVATE -ffp-contract=off)
endif()
ament_target_dependencies(minimal_vehicle_humble rclcpp sensor_msgs nav_msgs std_msgs tf2 tf2_ros slam_toolbox)
target_link_libraries(minimal_vehicle_humble
    stable_evidence "${sdk_async}" "${sdk_common}" "${sdk_karto}"
    Boost::thread Boost::serialization OpenSSL::Crypto)
