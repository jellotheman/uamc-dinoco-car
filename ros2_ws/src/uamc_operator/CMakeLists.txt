cmake_minimum_required(VERSION 3.16)
project(uamc_operator)

# The SignalObservation message has a field named `signals`, which Qt's keyword macro would eat.
# Nothing here uses Qt signals and slots; the views connect with lambdas.
add_compile_definitions(QT_NO_KEYWORDS)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(uamc_assessment REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_task REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

add_library(operator_core STATIC
  src/course_model.cpp
  src/display_data.cpp
  src/operator_state.cpp
  src/task_display.cpp
)
target_compile_features(operator_core PUBLIC cxx_std_17)
target_include_directories(operator_core PUBLIC src)
target_link_libraries(operator_core Qt5::Core)
ament_target_dependencies(operator_core uamc_interfaces)

add_executable(practice_view src/practice_view.cpp src/course_view.cpp)
target_compile_features(practice_view PRIVATE cxx_std_17)
target_link_libraries(practice_view operator_core Qt5::Widgets uamc_assessment::uamc_assessment
  uamc_task::uamc_task)
ament_target_dependencies(practice_view geometry_msgs rclcpp rclcpp_action sensor_msgs tf2_ros uamc_interfaces)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_operator_state test/test_operator_state.cpp)
  target_compile_features(test_operator_state PRIVATE cxx_std_17)
  target_link_libraries(test_operator_state operator_core)
  ament_add_gtest(test_course_model test/test_course_model.cpp)
  target_compile_features(test_course_model PRIVATE cxx_std_17)
  target_link_libraries(test_course_model operator_core)
  target_compile_definitions(test_course_model PRIVATE
    UAMC_OPERATOR_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  ament_add_gtest(test_task_display test/test_task_display.cpp)
  target_compile_features(test_task_display PRIVATE cxx_std_17)
  target_link_libraries(test_task_display operator_core)
  # Starts the installed view headless (Qt offscreen) against synthetic topics. ROS domain 80 is
  # this package's (see the testing guide's domain table).
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(view_launch_test test/test_view_launch.py
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=80 QT_QPA_PLATFORM=offscreen
    TIMEOUT 180)
endif()

install(TARGETS practice_view DESTINATION lib/${PROJECT_NAME})
ament_package()
