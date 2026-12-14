cmake_minimum_required(VERSION 3.16)
project(uamc_authority LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_course REQUIRED)
find_package(uamc_perception REQUIRED)
find_package(uamc_task REQUIRED)

add_library(authority_runtime STATIC
  src/motion_authority.cpp
  src/motion_authority_checks.cpp
  src/motion_authority_finish.cpp
)
target_include_directories(authority_runtime PUBLIC src)
ament_target_dependencies(authority_runtime rclcpp sensor_msgs uamc_interfaces tf2_ros)
target_link_libraries(authority_runtime uamc_perception::sample uamc_task::uamc_task uamc_course::uamc_course)

add_executable(motion_authority src/main.cpp)
target_link_libraries(motion_authority authority_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  find_package(tf2_msgs REQUIRED)
  include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/uamc_sharded_gtest.cmake)
  # SERIAL: dwell and freshness windows are measured against the real clock.
  uamc_add_sharded_gtest(test_terminal_continuity SHARDS 3 ISOLATED SERIAL
    SOURCES test/test_terminal_continuity.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  ament_target_dependencies(test_terminal_continuity rosgraph_msgs tf2_msgs)
  target_link_libraries(test_terminal_continuity authority_runtime)
  target_compile_definitions(test_terminal_continuity PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  ament_add_gtest(test_authority_rules test/test_authority_rules.cpp)
  target_link_libraries(test_authority_rules authority_runtime)
endif()

install(TARGETS motion_authority DESTINATION lib/${PROJECT_NAME})
ament_package()
