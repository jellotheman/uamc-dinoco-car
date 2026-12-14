cmake_minimum_required(VERSION 3.16)
project(uamc_course LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(uamc_assessment REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenSSL REQUIRED)

add_library(uamc_course SHARED
  src/sha256.cpp
  src/graphml.cpp
  src/overlay.cpp
  src/snapshot.cpp
  src/route.cpp
  src/reference.cpp
  src/course_route.cpp
  src/lane_spans.cpp
  src/speed_spans.cpp
  src/snapshot_json.cpp)
target_compile_features(uamc_course PUBLIC cxx_std_17)
target_include_directories(uamc_course PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
# The parsers and the hash stay private: no public header exposes their types.
target_link_libraries(uamc_course PRIVATE tinyxml2::tinyxml2 yaml-cpp OpenSSL::Crypto
  uamc_assessment::uamc_assessment)

# Sim-tool: writes the snapshot as JSON for the Python sim world writer.
add_executable(course_export src/course_export.cpp)
target_link_libraries(course_export uamc_course)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(course_test test/test_course.cpp)
  target_link_libraries(course_test uamc_course)
  ament_add_gtest(reference_test test/test_reference.cpp)
  target_link_libraries(reference_test uamc_course)
  ament_add_gtest(course_route_test test/test_course_route.cpp)
  target_link_libraries(course_route_test uamc_course)
  target_compile_definitions(course_route_test PRIVATE
    UAMC_COURSE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  ament_add_gtest(snapshot_json_test test/test_snapshot_json.cpp)
  target_link_libraries(snapshot_json_test uamc_course)
  target_compile_definitions(snapshot_json_test PRIVATE
    UAMC_COURSE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  target_compile_definitions(reference_test PRIVATE
    UAMC_COURSE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  target_compile_definitions(course_test PRIVATE
    UAMC_COURSE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS course_export RUNTIME DESTINATION lib/${PROJECT_NAME})
# The sim scenes read the real graph and the team practice overlay at launch.
install(DIRECTORY test/data/ DESTINATION share/${PROJECT_NAME}/data)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(TARGETS uamc_course EXPORT export_uamc_course
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_uamc_course HAS_LIBRARY_TARGET)
ament_package()
