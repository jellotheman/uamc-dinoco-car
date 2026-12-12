cmake_minimum_required(VERSION 3.16)
project(uamc_localization LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(uamc_assessment REQUIRED)
find_package(uamc_course REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_task REQUIRED)

# The ROS-free estimator: route state, odometry prediction, landmark snaps and the jump gate.
add_library(route_localizer STATIC src/route_localizer.cpp)
target_compile_features(route_localizer PUBLIC cxx_std_17)
target_compile_options(route_localizer PRIVATE -Wall -Wextra)
set_target_properties(route_localizer PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(route_localizer PUBLIC include)
target_link_libraries(route_localizer PUBLIC uamc_course::uamc_course uamc_assessment::uamc_assessment)

add_library(course_matcher_node STATIC src/course_matcher_node.cpp)
target_compile_options(course_matcher_node PRIVATE -Wall -Wextra)
set_target_properties(course_matcher_node PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(course_matcher_node PUBLIC src)
ament_target_dependencies(course_matcher_node PUBLIC geometry_msgs nav_msgs rclcpp tf2_ros uamc_interfaces)
target_link_libraries(course_matcher_node PUBLIC route_localizer uamc_task::uamc_task)

add_executable(course_matcher src/course_matcher_main.cpp)
target_compile_options(course_matcher PRIVATE -Wall -Wextra)
target_link_libraries(course_matcher course_matcher_node)
install(TARGETS course_matcher DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(tf2_msgs REQUIRED)
  ament_add_gtest(route_localizer_test test/test_route_localizer.cpp)
  target_link_libraries(route_localizer_test route_localizer)
  target_compile_definitions(route_localizer_test PRIVATE
    UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
  # Each run gets its own ROS domain from the isolated runner.
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(course_matcher_node_test test/test_course_matcher_node.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TIMEOUT 120)
  target_link_libraries(course_matcher_node_test course_matcher_node)
  ament_target_dependencies(course_matcher_node_test tf2_msgs)
  target_compile_definitions(course_matcher_node_test PRIVATE
    UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")
endif()

ament_package()
