cmake_minimum_required(VERSION 3.16)
project(uamc_tracking_nav2 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(uamc_tracking REQUIRED)

# The host is a tracker plugin: callers load it by class name through
# uamc_tracking's loader and link only that.
add_library(nav2_controller_tracker SHARED src/nav2_controller_tracker.cpp)
target_compile_features(nav2_controller_tracker PUBLIC cxx_std_17)
target_include_directories(nav2_controller_tracker PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
ament_target_dependencies(nav2_controller_tracker PUBLIC
  geometry_msgs lifecycle_msgs nav2_core nav2_costmap_2d nav2_util nav_msgs pluginlib rclcpp rclcpp_lifecycle
  tf2_ros uamc_tracking)

# A process of its own for tests and shutdown measurements.
add_executable(tracker_probe src/tracker_probe.cpp)
target_link_libraries(tracker_probe nav2_controller_tracker uamc_tracking::tracker_loader)

pluginlib_export_plugin_description_file(uamc_tracking plugins.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS nav2_controller_tracker
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS tracker_probe DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # An isolated test domain per run (the process test below pins its own, 89, checked by
  # test_host_process.py).
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(nav2_host_test test/test_host.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 240)
  target_link_libraries(nav2_host_test nav2_controller_tracker uamc_tracking::tracker_loader)
  target_compile_definitions(nav2_host_test PRIVATE
    UAMC_TEST_PARAMS="${CMAKE_CURRENT_SOURCE_DIR}/test/rpp_params.yaml")
  ament_add_ros_isolated_pytest_test(nav2_host_process_test test/test_host_process.py
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 240)
endif()

ament_export_include_directories(include)
ament_export_libraries(nav2_controller_tracker)
ament_export_dependencies(
  geometry_msgs lifecycle_msgs nav2_core nav2_costmap_2d nav2_util nav_msgs pluginlib rclcpp rclcpp_lifecycle
  tf2_ros uamc_tracking)
ament_package()
