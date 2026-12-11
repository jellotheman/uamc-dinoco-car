cmake_minimum_required(VERSION 3.16)
project(uamc_task LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

add_library(uamc_task SHARED src/task_definition.cpp)
target_compile_features(uamc_task PUBLIC cxx_std_17)
target_include_directories(uamc_task PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

# The launch layer (Python) reads the registry from this file, so the C++ definitions stay the
# only place a task is described.
add_executable(dump_registry src/dump_registry.cpp)
target_link_libraries(dump_registry uamc_task)
set(TASKS_JSON "${CMAKE_CURRENT_BINARY_DIR}/tasks.json")
add_custom_command(OUTPUT "${TASKS_JSON}"
  COMMAND dump_registry "${TASKS_JSON}"
  DEPENDS dump_registry
  COMMENT "Writing the task registry")
add_custom_target(task_registry_json ALL DEPENDS "${TASKS_JSON}")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(task_definition_test test/test_task_definition.cpp)
  target_link_libraries(task_definition_test uamc_task)
endif()

# The Python reader of tasks.json (launch layer, session validator, simulator).
ament_python_install_package(${PROJECT_NAME})

install(FILES "${TASKS_JSON}" DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(TARGETS uamc_task EXPORT export_uamc_task
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_uamc_task HAS_LIBRARY_TARGET)
ament_package()
