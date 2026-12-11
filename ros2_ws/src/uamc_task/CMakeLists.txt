cmake_minimum_required(VERSION 3.16)
project(uamc_task LANGUAGES CXX)

find_package(ament_cmake REQUIRED)

add_library(uamc_task SHARED src/task_definition.cpp)
target_compile_features(uamc_task PUBLIC cxx_std_17)
target_include_directories(uamc_task PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(task_definition_test test/test_task_definition.cpp)
  target_link_libraries(task_definition_test uamc_task)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS uamc_task EXPORT export_uamc_task
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_uamc_task HAS_LIBRARY_TARGET)
ament_package()
