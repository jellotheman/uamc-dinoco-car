cmake_minimum_required(VERSION 3.16)
project(uamc_operator)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(uamc_assessment REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_task REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(operator_core STATIC
  src/display_data.cpp
  src/operator_state.cpp
)
target_compile_features(operator_core PUBLIC cxx_std_17)
target_include_directories(operator_core PUBLIC src)
ament_target_dependencies(operator_core uamc_interfaces)

add_executable(practice_view src/practice_view.cpp src/course_view.cpp)
target_compile_features(practice_view PRIVATE cxx_std_17)
target_link_libraries(practice_view operator_core Qt5::Widgets uamc_assessment::uamc_assessment
  uamc_task::uamc_task)
ament_target_dependencies(practice_view geometry_msgs rclcpp rclcpp_action sensor_msgs uamc_interfaces)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_operator_state test/test_operator_state.cpp)
  target_compile_features(test_operator_state PRIVATE cxx_std_17)
  target_link_libraries(test_operator_state operator_core)
endif()

install(TARGETS practice_view DESTINATION lib/${PROJECT_NAME})
ament_package()
