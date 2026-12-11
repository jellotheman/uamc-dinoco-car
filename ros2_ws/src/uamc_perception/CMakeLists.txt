cmake_minimum_required(VERSION 3.16)
project(uamc_perception LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d imgproc)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(uamc_assessment REQUIRED)
find_package(uamc_course REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_task REQUIRED)

add_library(sample INTERFACE)
target_compile_features(sample INTERFACE cxx_std_17)
target_include_directories(sample INTERFACE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_link_libraries(sample INTERFACE
  builtin_interfaces::builtin_interfaces__rosidl_generator_cpp)

add_library(course_observations STATIC src/course_observations.cpp)
target_include_directories(course_observations PUBLIC src)
ament_target_dependencies(course_observations tf2)
target_link_libraries(course_observations sample uamc_assessment::uamc_assessment ${OpenCV_LIBS})

# Seen marks to T3a landmark events (source camera), and binding a mark to an overlay landmark ID.
add_library(landmark_events STATIC src/landmark_events.cpp)
target_include_directories(landmark_events PUBLIC src)
target_compile_features(landmark_events PUBLIC cxx_std_17)
ament_target_dependencies(landmark_events PUBLIC std_msgs uamc_interfaces)
target_link_libraries(landmark_events PUBLIC course_observations uamc_course::uamc_course)

add_library(camera_model STATIC src/camera_model.cpp)
target_include_directories(camera_model PUBLIC src)
target_compile_features(camera_model PUBLIC cxx_std_17)
ament_target_dependencies(camera_model sensor_msgs)

add_executable(lane_perception src/lane_perception.cpp)
target_compile_features(lane_perception PRIVATE cxx_std_17)
ament_target_dependencies(lane_perception
  cv_bridge geometry_msgs nav_msgs rclcpp sensor_msgs tf2 tf2_geometry_msgs tf2_ros uamc_interfaces)
target_link_libraries(lane_perception course_observations camera_model landmark_events)

add_executable(stopping_assessment src/stopping_assessment.cpp)
ament_target_dependencies(stopping_assessment
  geometry_msgs rclcpp sensor_msgs tf2 tf2_geometry_msgs tf2_ros uamc_interfaces)
target_link_libraries(stopping_assessment course_observations uamc_task::uamc_task)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(sample_freshness_test test/test_sample_freshness.cpp)
  target_link_libraries(sample_freshness_test sample)
  ament_add_gtest(course_observations_test test/test_course_observations.cpp)
  target_link_libraries(course_observations_test course_observations)
  ament_add_gtest(landmark_events_test test/test_landmark_events.cpp)
  target_link_libraries(landmark_events_test landmark_events)
  ament_add_gtest(camera_model_test test/test_camera_model.cpp)
  target_link_libraries(camera_model_test course_observations camera_model)
  find_package(ament_cmake_pytest REQUIRED)
  # Runs the installed lane_perception against rendered images; the ROS domain is pinned.
  ament_add_pytest_test(lane_perception_node_test test/test_lane_perception_node.py
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=95
    TIMEOUT 120)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS sample EXPORT export_uamc_perception)
install(TARGETS lane_perception stopping_assessment DESTINATION lib/${PROJECT_NAME})
ament_export_dependencies(builtin_interfaces)
ament_export_targets(export_uamc_perception)
ament_package()
