cmake_minimum_required(VERSION 3.16)
project(uamc_tracking LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)

add_library(lane_steering INTERFACE)
target_compile_features(lane_steering INTERFACE cxx_std_17)
target_include_directories(lane_steering INTERFACE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

# The tracker implementations are plugins; the loader is what callers link.
add_library(pure_pursuit_tracker SHARED src/pure_pursuit_tracker.cpp)
target_compile_features(pure_pursuit_tracker PUBLIC cxx_std_17)
target_include_directories(pure_pursuit_tracker PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_link_libraries(pure_pursuit_tracker PUBLIC lane_steering pluginlib::pluginlib)

add_library(tracker_loader SHARED src/tracker_loader.cpp)
target_compile_features(tracker_loader PUBLIC cxx_std_17)
target_include_directories(tracker_loader PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_link_libraries(tracker_loader PUBLIC pluginlib::pluginlib)

pluginlib_export_plugin_description_file(uamc_tracking plugins.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(lane_steering_test test/test_lane_steering.cpp)
  target_link_libraries(lane_steering_test lane_steering)
  ament_add_gtest(tracker_test test/test_tracker.cpp)
  target_link_libraries(tracker_test tracker_loader)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS lane_steering EXPORT export_uamc_tracking)
install(TARGETS pure_pursuit_tracker tracker_loader EXPORT export_uamc_tracking
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_uamc_tracking)
ament_export_dependencies(pluginlib)
ament_package()
