cmake_minimum_required(VERSION 3.16)
project(uamc_perception LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d imgproc imgcodecs)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(vision_msgs REQUIRED)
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

# Frame voting: the one voter, shared by the observation core and the white-mark confirmation.
add_library(frame_voter STATIC src/frame_voter.cpp)
target_include_directories(frame_voter PUBLIC src)
target_compile_features(frame_voter PUBLIC cxx_std_17)
set_target_properties(frame_voter PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(course_observations STATIC src/course_observations.cpp)
target_include_directories(course_observations PUBLIC src)
ament_target_dependencies(course_observations tf2)
target_link_libraries(course_observations frame_voter sample camera_model uamc_assessment::uamc_assessment ${OpenCV_LIBS})

# Seen marks to T3a landmark events (source camera), and binding a mark to an overlay landmark ID.
add_library(landmark_events STATIC src/landmark_events.cpp src/bay_landmarks.cpp)
target_include_directories(landmark_events PUBLIC src)
target_compile_features(landmark_events PUBLIC cxx_std_17)
ament_target_dependencies(landmark_events PUBLIC std_msgs uamc_interfaces)
target_link_libraries(landmark_events PUBLIC course_observations uamc_course::uamc_course)

# The course, route and route position a node binds landmarks with (lane and observation nodes).
add_library(route_binding STATIC src/route_binding.cpp)
target_include_directories(route_binding PUBLIC src)
target_compile_features(route_binding PUBLIC cxx_std_17)
set_target_properties(route_binding PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(route_binding PUBLIC rclcpp uamc_interfaces)
target_link_libraries(route_binding PUBLIC landmark_events)

add_library(camera_model STATIC src/camera_model.cpp)
target_include_directories(camera_model PUBLIC src)
target_compile_features(camera_model PUBLIC cxx_std_17)
ament_target_dependencies(camera_model sensor_msgs)
target_link_libraries(camera_model ${OpenCV_LIBS})

# 2-D detection (T8a): preprocess, YOLOX decode, NMS and the backend seam, with no NCNN or ROS.
add_library(detection_core STATIC src/detection_core.cpp src/yolox_detector.cpp)
target_include_directories(detection_core PUBLIC src)
target_compile_features(detection_core PUBLIC cxx_std_17)
set_target_properties(detection_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(detection_core PUBLIC ${OpenCV_LIBS})

# Observation cores (T8b, D5): frame voting, range (known size, LiDAR) and light state. Pure C++.
add_library(observation_core STATIC
  src/light_state.cpp src/range_estimation.cpp src/observation_pipeline.cpp)
target_include_directories(observation_core PUBLIC src)
target_compile_features(observation_core PUBLIC cxx_std_17)
set_target_properties(observation_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(observation_core PUBLIC tf2)
target_link_libraries(observation_core PUBLIC frame_voter camera_model uamc_assessment::uamc_assessment ${OpenCV_LIBS})

# Offline evaluation (T8c, D5): per object and distance band, found or not, range and light state
# through the same cores. Pure C++; `evaluate_detector` (below) is the command line around it.
add_library(evaluation_core STATIC src/evaluation_core.cpp)
target_include_directories(evaluation_core PUBLIC src)
target_compile_features(evaluation_core PUBLIC cxx_std_17)
set_target_properties(evaluation_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(evaluation_core PUBLIC observation_core)

# NCNN is optional: without it the detector node still builds and runs idle (it says so), and the
# NCNN backend and its test are skipped. `-Dncnn_DIR=<prefix>/lib/cmake/ncnn` (or the prefix in
# CMAKE_PREFIX_PATH) selects a user-prefix install; the package README says how to get one.
if(DEFINED ENV{UAMC_NCNN_PREFIX})
  list(APPEND CMAKE_PREFIX_PATH "$ENV{UAMC_NCNN_PREFIX}")
endif()
find_package(ncnn QUIET)
if(ncnn_FOUND)
  message(STATUS "uamc_perception: NCNN ${ncnn_VERSION} found (${ncnn_DIR}); building the NCNN detector backend")
  add_library(ncnn_backend STATIC src/ncnn_backend.cpp)
  target_include_directories(ncnn_backend PUBLIC src)
  target_compile_features(ncnn_backend PUBLIC cxx_std_17)
  set_target_properties(ncnn_backend PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_link_libraries(ncnn_backend PUBLIC detection_core ncnn)
  # Offline smoke and evaluation tool: the node's detector without ROS.
  add_executable(detect_image src/detect_image_main.cpp)
  target_link_libraries(detect_image ncnn_backend ${OpenCV_LIBS})
else()
  message(STATUS "uamc_perception: NCNN not found; building the detector without its NCNN backend "
    "(the node runs idle) and skipping the NCNN tests. Set -Dncnn_DIR=<prefix>/lib/cmake/ncnn, see README")
endif()

# The evaluation command line (T8c): oracle mode always, model mode when NCNN is there.
add_executable(evaluate_detector src/evaluate_detector_main.cpp)
target_link_libraries(evaluate_detector evaluation_core detection_core ${OpenCV_LIBS})
if(ncnn_FOUND)
  target_compile_definitions(evaluate_detector PRIVATE UAMC_HAVE_NCNN)
  target_link_libraries(evaluate_detector ncnn_backend)
endif()

# The detector node: one composable component, also run standalone as `object_detector`.
add_library(detector_node SHARED src/detector_node.cpp)
target_compile_features(detector_node PUBLIC cxx_std_17)
target_include_directories(detector_node PUBLIC src)
ament_target_dependencies(detector_node PUBLIC cv_bridge rclcpp rclcpp_components sensor_msgs vision_msgs)
target_link_libraries(detector_node PUBLIC detection_core)
if(ncnn_FOUND)
  target_compile_definitions(detector_node PRIVATE UAMC_HAVE_NCNN)
  target_link_libraries(detector_node PRIVATE ncnn_backend)
endif()
rclcpp_components_register_node(detector_node PLUGIN "uamc::detection::DetectorNode" EXECUTABLE object_detector)

# The observation node (T8b): one composable component, also run standalone as `observation_node`.
add_library(observation_component SHARED src/observation_node.cpp src/route_occupancy.cpp)
target_compile_features(observation_component PUBLIC cxx_std_17)
target_include_directories(observation_component PUBLIC src)
ament_target_dependencies(observation_component PUBLIC
  cv_bridge rclcpp rclcpp_components sensor_msgs tf2 tf2_geometry_msgs tf2_ros uamc_interfaces
  vision_msgs)
target_link_libraries(observation_component PUBLIC observation_core route_binding)
rclcpp_components_register_node(observation_component PLUGIN "uamc::observation::ObservationNode"
  EXECUTABLE observation_node)

add_executable(lane_perception src/lane_perception.cpp)
target_compile_features(lane_perception PRIVATE cxx_std_17)
ament_target_dependencies(lane_perception
  cv_bridge geometry_msgs nav_msgs rclcpp sensor_msgs tf2 tf2_geometry_msgs tf2_ros uamc_interfaces)
target_link_libraries(lane_perception course_observations camera_model route_binding)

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
  target_compile_definitions(course_observations_test PRIVATE
    UAMC_PERCEPTION_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  ament_add_gtest(landmark_events_test test/test_landmark_events.cpp)
  target_link_libraries(landmark_events_test landmark_events)
  ament_add_gtest(route_occupancy_test test/test_route_occupancy.cpp)
  target_link_libraries(route_occupancy_test observation_component)
  ament_add_gtest(bay_landmarks_test test/test_bay_landmarks.cpp)
  target_link_libraries(bay_landmarks_test landmark_events)
  ament_add_gtest(camera_model_test test/test_camera_model.cpp)
  target_link_libraries(camera_model_test course_observations camera_model)
  foreach(name frame_voter light_state range_estimation observation_pipeline)
    ament_add_gtest(${name}_test test/test_${name}.cpp)
    target_link_libraries(${name}_test observation_core)
  endforeach()
  ament_add_gtest(evaluation_core_test test/test_evaluation_core.cpp)
  target_link_libraries(evaluation_core_test evaluation_core)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(observation_node_test test/test_observation_node.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TIMEOUT 120)
  target_link_libraries(observation_node_test observation_component)
  ament_add_gtest(detection_core_test test/test_detection_core.cpp)
  target_link_libraries(detection_core_test detection_core)
  ament_add_ros_isolated_gtest(detector_node_test test/test_detector_node.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TIMEOUT 120)
  target_link_libraries(detector_node_test detector_node)
  if(ncnn_FOUND)
    ament_add_gtest(ncnn_backend_test test/test_ncnn_backend.cpp)
    target_link_libraries(ncnn_backend_test ncnn_backend)
  endif()
  find_package(ament_cmake_pytest REQUIRED)
  # Runs the installed lane_perception against rendered images on an isolated ROS domain.
  ament_add_ros_isolated_pytest_test(lane_perception_node_test test/test_lane_perception_node.py
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 120)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS sample EXPORT export_uamc_perception)
install(TARGETS lane_perception stopping_assessment DESTINATION lib/${PROJECT_NAME})
install(TARGETS observation_component ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS detector_node ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS evaluate_detector DESTINATION lib/${PROJECT_NAME})
if(ncnn_FOUND)
  install(TARGETS detect_image DESTINATION lib/${PROJECT_NAME})
endif()
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(builtin_interfaces)
ament_export_targets(export_uamc_perception)
ament_package()
