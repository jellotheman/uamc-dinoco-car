cmake_minimum_required(VERSION 3.16)
project(uamc_tracking LANGUAGES CXX)

find_package(ament_cmake REQUIRED)

add_library(lane_steering INTERFACE)
target_compile_features(lane_steering INTERFACE cxx_std_17)
target_include_directories(lane_steering INTERFACE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(lane_steering_test test/test_lane_steering.cpp)
  target_link_libraries(lane_steering_test lane_steering)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS lane_steering EXPORT export_uamc_tracking)
ament_export_targets(export_uamc_tracking)
ament_package()
