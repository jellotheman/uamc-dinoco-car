cmake_minimum_required(VERSION 3.16)
project(uamc_mission LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(uamc_assessment REQUIRED)
find_package(uamc_course REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_perception REQUIRED)
find_package(uamc_sim_guard REQUIRED)
find_package(uamc_task REQUIRED)
find_package(uamc_tracking REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(practice_driving STATIC
  src/arbiter.cpp
  src/basic_handlers.cpp
  src/bypass_car_guard.cpp
  src/bypass.cpp
  src/costmap_clearance.cpp
  src/maneuver_path.cpp
  src/basic_policy.cpp
  src/parking_handler.cpp
  src/parking_plan.cpp
  src/qualification_policy.cpp
  src/reference_adapter.cpp
  src/route_binding.cpp
  src/route_bypass.cpp
  src/route_driver.cpp
  src/route_lane_source.cpp
  src/route_steering.cpp
  src/route_steps.cpp
  src/signal_handler.cpp
  src/stop_target.cpp
  src/task_policy.cpp
  src/terminal_driver.cpp
  src/yield_handler.cpp
  src/speed_zone_handler.cpp)
target_compile_features(practice_driving PUBLIC cxx_std_17)
target_include_directories(practice_driving PUBLIC include)
target_link_libraries(practice_driving PUBLIC uamc_assessment::uamc_assessment
  uamc_course::uamc_course uamc_task::uamc_task uamc_tracking::tracker_loader)

add_library(practice_mission_node STATIC
  src/basic_course.cpp src/decision_record.cpp src/practice_mission.cpp src/route_obstruction.cpp
  src/task_state_publisher.cpp)
target_compile_features(practice_mission_node PUBLIC cxx_std_17)
target_include_directories(practice_mission_node PUBLIC include PRIVATE src)
ament_target_dependencies(practice_mission_node
  diagnostic_msgs nav_msgs rclcpp rclcpp_action sensor_msgs tf2_geometry_msgs tf2_ros uamc_interfaces)
target_link_libraries(practice_mission_node
  practice_driving uamc_perception::sample uamc_tracking::tracker_loader)

add_executable(practice_mission src/main.cpp)
target_link_libraries(practice_mission practice_mission_node)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(bypass_car_guard_test test/test_bypass_car_guard.cpp)
  target_link_libraries(bypass_car_guard_test practice_driving)
  ament_add_gtest(costmap_clearance_test test/test_costmap_clearance.cpp)
  target_link_libraries(costmap_clearance_test practice_driving)
  ament_add_gtest(bypass_test test/test_bypass.cpp)
  target_link_libraries(bypass_test practice_driving)
  ament_add_gtest(route_bypass_test test/test_route_bypass.cpp)
  target_link_libraries(route_bypass_test practice_mission_node)
  target_compile_definitions(route_bypass_test PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  ament_add_gtest(basic_policy_test test/test_basic_policy.cpp)
  target_link_libraries(basic_policy_test practice_driving)
  ament_add_gtest(qualification_policy_test test/test_qualification_policy.cpp)
  target_link_libraries(qualification_policy_test practice_driving)
  ament_add_gtest(arbiter_test test/test_arbiter.cpp)
  target_link_libraries(arbiter_test practice_driving)
  ament_add_gtest(stop_target_test test/test_stop_target.cpp)
  target_link_libraries(stop_target_test practice_driving)
  ament_add_gtest(signal_observations_test test/test_signal_observations.cpp)
  target_link_libraries(signal_observations_test practice_mission_node)
  ament_add_gtest(signal_handler_test test/test_signal_handler.cpp)
  target_link_libraries(signal_handler_test practice_driving)
  ament_add_gtest(roundabout_handler_test test/test_roundabout_handler.cpp)
  target_link_libraries(roundabout_handler_test practice_driving)
  target_compile_definitions(roundabout_handler_test PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  ament_add_gtest(speed_zone_handler_test test/test_speed_zone_handler.cpp)
  target_link_libraries(speed_zone_handler_test practice_driving)
  ament_add_gtest(yield_handler_test test/test_yield_handler.cpp)
  target_link_libraries(yield_handler_test practice_driving)
  target_compile_definitions(yield_handler_test PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  ament_add_gtest(route_lane_source_test test/test_route_lane_source.cpp)
  target_link_libraries(route_lane_source_test practice_driving)
  ament_add_gtest(route_steps_test test/test_route_steps.cpp)
  target_link_libraries(route_steps_test practice_driving)
  target_compile_definitions(route_steps_test PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  target_compile_definitions(stop_target_test PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  ament_add_gtest(parking_handler_test test/test_parking_handler.cpp)
  target_link_libraries(parking_handler_test practice_driving)
  target_compile_definitions(parking_handler_test PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  ament_add_gtest(maneuver_path_test test/test_maneuver_path.cpp)
  target_link_libraries(maneuver_path_test practice_driving)
  ament_add_gtest(parking_plan_test test/test_parking_plan.cpp)
  target_link_libraries(parking_plan_test practice_driving)
  ament_add_gtest(basic_handlers_test test/test_basic_handlers.cpp)
  target_link_libraries(basic_handlers_test practice_driving)
  ament_add_gtest(obstacle_stop_handler_test test/test_obstacle_stop_handler.cpp)
  target_link_libraries(obstacle_stop_handler_test practice_driving)
  ament_add_gtest(course_context_test test/test_course_context.cpp)
  target_link_libraries(course_context_test practice_mission_node)
  ament_add_gtest(task_state_publisher_test test/test_task_state_publisher.cpp)
  target_include_directories(task_state_publisher_test PRIVATE src)
  target_link_libraries(task_state_publisher_test practice_mission_node)
  ament_add_gtest(route_driver_test test/test_route_driver.cpp)
  target_link_libraries(route_driver_test practice_driving)
  target_compile_definitions(route_driver_test PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  ament_add_gtest(route_steering_test test/test_route_steering.cpp)
  target_link_libraries(route_steering_test practice_driving)
  ament_add_gtest(reference_adapter_test test/test_reference_adapter.cpp)
  target_link_libraries(reference_adapter_test practice_driving)
  ament_add_gtest(diagnostic_trust_test test/test_diagnostic_trust.cpp)
  target_include_directories(diagnostic_trust_test PRIVATE include)
  ament_add_gtest(steering_hold_test test/test_steering_hold.cpp)
  target_include_directories(steering_hold_test PRIVATE include)
  ament_add_gtest(task_policy_test test/test_task_policy.cpp)
  target_link_libraries(task_policy_test practice_driving)
  ament_add_gtest(route_hold_give_up_test test/test_route_hold_give_up.cpp)
  target_link_libraries(route_hold_give_up_test practice_driving)
  ament_add_gtest(task_runner_test test/test_task_runner.cpp)
  target_link_libraries(task_runner_test practice_driving)
  ament_add_gtest(terminal_driver_test test/test_terminal_driver.cpp)
  target_link_libraries(terminal_driver_test practice_driving)
  ament_add_gtest(route_progress_cursor_test test/test_route_progress_cursor.cpp)
  target_link_libraries(route_progress_cursor_test practice_mission_node)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(practice_mission_node_test test/test_practice_mission_run.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(practice_mission_node_test practice_mission_node)
  target_compile_definitions(practice_mission_node_test PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  ament_add_ros_isolated_gtest(basic_mission_bypass_test test/test_basic_mission_bypass.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(basic_mission_bypass_test practice_mission_node)
  # Mission with the Nav2 host, loaded by class name; each run has an isolated ROS domain.
  find_package(uamc_tracking_nav2 REQUIRED)
  # The bypass's points through the adapter to pure pursuit and to the host, and two hosts side by side.
  ament_add_ros_isolated_gtest(bypass_tracking_test test/test_bypass_tracking.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 180)
  target_link_libraries(bypass_tracking_test practice_driving)
  ament_target_dependencies(bypass_tracking_test geometry_msgs rclcpp tf2_ros)
  include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/uamc_sharded_gtest.cmake)
  # SERIAL: the stale-lane and hold cases race 180-310 ms real-time windows.
  uamc_add_sharded_gtest(mission_nav2_host_test SHARDS 4 ISOLATED SERIAL TIMEOUT 120
    SOURCES test/test_mission_nav2_host.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(mission_nav2_host_test practice_mission_node)
  ament_target_dependencies(mission_nav2_host_test diagnostic_msgs nav_msgs rclcpp rclcpp_action tf2_ros uamc_interfaces)
endif()

# SIMULATION ONLY: drives the car along the course route for the course matcher's sim check (T5).
# It refuses to start outside a simulation session (uamc_sim_guard).
add_executable(sim_route_driver src/sim_route_driver.cpp)
target_compile_features(sim_route_driver PRIVATE cxx_std_17)
target_compile_options(sim_route_driver PRIVATE -Wall -Wextra)
ament_target_dependencies(sim_route_driver geometry_msgs nav_msgs rclcpp)
target_link_libraries(sim_route_driver practice_driving uamc_sim_guard::uamc_sim_guard)

install(TARGETS practice_mission sim_route_driver DESTINATION lib/${PROJECT_NAME})
ament_package()
