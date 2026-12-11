cmake_minimum_required(VERSION 3.16)
project(uamc_assessment LANGUAGES CXX)

find_package(ament_cmake REQUIRED)

add_library(uamc_assessment SHARED src/assessment.cpp)
target_compile_features(uamc_assessment PUBLIC cxx_std_17)
target_include_directories(uamc_assessment PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(assessment_test test/test_assessment.cpp)
  target_link_libraries(assessment_test uamc_assessment)
  ament_add_gtest(angle_test test/test_angle.cpp)
  target_link_libraries(angle_test uamc_assessment)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS uamc_assessment EXPORT export_uamc_assessment
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_uamc_assessment HAS_LIBRARY_TARGET)
ament_package()
