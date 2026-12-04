cmake_minimum_required(VERSION 3.16)
project(uamc_mission LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(uamc_assessment REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_perception REQUIRED)
find_package(uamc_tracking REQUIRED)

add_library(practice_driving STATIC
  src/basic_bypass.cpp
  src/basic_policy.cpp
  src/qualification_policy.cpp
  src/task_policy.cpp
  src/terminal_driver.cpp)
target_compile_features(practice_driving PUBLIC cxx_std_17)
target_include_directories(practice_driving PUBLIC include)
target_link_libraries(practice_driving PUBLIC uamc_assessment::uamc_assessment)

add_executable(practice_mission src/basic_course.cpp src/practice_mission.cpp)
ament_target_dependencies(practice_mission
  rclcpp rclcpp_action sensor_msgs tf2_geometry_msgs tf2_ros uamc_interfaces)
target_link_libraries(practice_mission
  practice_driving uamc_perception::sample uamc_tracking::lane_steering)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(basic_bypass_test test/test_basic_bypass.cpp)
  target_link_libraries(basic_bypass_test practice_driving)
  ament_add_gtest(basic_policy_test test/test_basic_policy.cpp)
  target_link_libraries(basic_policy_test practice_driving)
  ament_add_gtest(qualification_policy_test test/test_qualification_policy.cpp)
  target_link_libraries(qualification_policy_test practice_driving)
  ament_add_gtest(task_policy_test test/test_task_policy.cpp)
  target_link_libraries(task_policy_test practice_driving)
  ament_add_gtest(terminal_driver_test test/test_terminal_driver.cpp)
  target_link_libraries(terminal_driver_test practice_driving)
endif()

install(TARGETS practice_mission DESTINATION lib/${PROJECT_NAME})
ament_package()
