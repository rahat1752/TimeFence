cmake_minimum_required(VERSION 3.8)
project(timefence_sensor_extractors)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rmw_fastrtps_shared_cpp REQUIRED)
find_package(px4_msgs QUIET)

include_directories(include)

function(add_timefence_extractor target source)
  add_library(${target} SHARED ${source})
  ament_target_dependencies(
    ${target}
    builtin_interfaces
    rmw_fastrtps_shared_cpp
    ${ARGN})
  install(TARGETS ${target}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
endfunction()

add_timefence_extractor(timefence_image_extractor src/image_extractor.cpp sensor_msgs)
add_timefence_extractor(timefence_pointcloud2_extractor src/pointcloud2_extractor.cpp sensor_msgs)
add_timefence_extractor(timefence_imu_extractor src/imu_extractor.cpp sensor_msgs)
add_timefence_extractor(timefence_navsatfix_extractor src/navsatfix_extractor.cpp sensor_msgs)
add_timefence_extractor(timefence_laserscan_extractor src/laserscan_extractor.cpp sensor_msgs)
add_timefence_extractor(timefence_odometry_extractor src/odometry_extractor.cpp nav_msgs)
add_timefence_extractor(timefence_clock_extractor src/clock_extractor.cpp rosgraph_msgs)

if(px4_msgs_FOUND)
  message(STATUS "px4_msgs found: building PX4 timestamp extractors")
  add_timefence_extractor(
    timefence_px4_vehicle_local_position_extractor
    src/px4_vehicle_local_position_extractor.cpp px4_msgs)
  add_timefence_extractor(
    timefence_px4_vehicle_odometry_extractor
    src/px4_vehicle_odometry_extractor.cpp px4_msgs)
  add_timefence_extractor(
    timefence_px4_vehicle_attitude_extractor
    src/px4_vehicle_attitude_extractor.cpp px4_msgs)
  add_timefence_extractor(
    timefence_px4_vehicle_global_position_extractor
    src/px4_vehicle_global_position_extractor.cpp px4_msgs)
  add_timefence_extractor(
    timefence_px4_sensor_gps_extractor
    src/px4_sensor_gps_extractor.cpp px4_msgs)
  add_timefence_extractor(
    timefence_px4_vehicle_imu_extractor
    src/px4_vehicle_imu_extractor.cpp px4_msgs)
else()
  message(WARNING "px4_msgs not found. Standard ROS sensor extractors will be built; PX4 extractors can be added later by sourcing the px4_msgs overlay and rebuilding.")
endif()

install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_package()
