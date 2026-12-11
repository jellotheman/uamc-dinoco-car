cmake_minimum_required(VERSION 3.16)
project(uamc_authority LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_perception REQUIRED)
find_package(uamc_task REQUIRED)

add_library(authority_runtime STATIC
  src/motion_authority.cpp
  src/motion_authority_checks.cpp
  src/motion_authority_finish.cpp
)
target_include_directories(authority_runtime PUBLIC src)
ament_target_dependencies(authority_runtime rclcpp sensor_msgs uamc_interfaces)
target_link_libraries(authority_runtime uamc_perception::sample uamc_task::uamc_task)

add_executable(motion_authority src/main.cpp)
target_link_libraries(motion_authority authority_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  ament_add_gtest(test_terminal_continuity test/test_terminal_continuity.cpp)
  ament_target_dependencies(test_terminal_continuity rosgraph_msgs)
  target_link_libraries(test_terminal_continuity authority_runtime)
  ament_add_gtest(test_authority_rules test/test_authority_rules.cpp)
  target_link_libraries(test_authority_rules authority_runtime)
endif()

install(TARGETS motion_authority DESTINATION lib/${PROJECT_NAME})
ament_package()
