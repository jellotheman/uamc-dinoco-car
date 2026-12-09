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
  # The ROS domain is pinned here and checked by test_host_process.py.
  ament_add_gtest(nav2_host_test test/test_host.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=89
    TIMEOUT 240)
  target_link_libraries(nav2_host_test nav2_controller_tracker uamc_tracking::tracker_loader)
  target_compile_definitions(nav2_host_test PRIVATE
    UAMC_TEST_PARAMS="${CMAKE_CURRENT_SOURCE_DIR}/test/rpp_params.yaml")
  ament_add_pytest_test(nav2_host_process_test test/test_host_process.py
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=89
    TIMEOUT 240)
  # Both run on domain 89 and publish odom -> base_link: never side by side.
  set_tests_properties(nav2_host_test nav2_host_process_test PROPERTIES RESOURCE_LOCK ros_domain_89)
endif()

ament_export_include_directories(include)
ament_export_libraries(nav2_controller_tracker)
ament_export_dependencies(
  geometry_msgs lifecycle_msgs nav2_core nav2_costmap_2d nav2_util nav_msgs pluginlib rclcpp rclcpp_lifecycle
  tf2_ros uamc_tracking)
ament_package()
