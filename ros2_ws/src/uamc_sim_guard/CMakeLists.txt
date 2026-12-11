cmake_minimum_required(VERSION 3.16)
project(uamc_sim_guard LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(uamc_sim_guard SHARED src/session_guard.cpp)
target_compile_features(uamc_sim_guard PUBLIC cxx_std_17)
target_compile_options(uamc_sim_guard PRIVATE -Wall -Wextra)
target_include_directories(uamc_sim_guard PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
# yaml-cpp reads the session JSON; no public header exposes it.
target_link_libraries(uamc_sim_guard PRIVATE yaml-cpp::yaml-cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(session_guard_test test/test_session_guard.cpp)
  target_link_libraries(session_guard_test uamc_sim_guard)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(session_guard_py_test test/test_session_guard.py)
endif()

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(TARGETS uamc_sim_guard EXPORT export_uamc_sim_guard
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_uamc_sim_guard HAS_LIBRARY_TARGET)
ament_export_dependencies(yaml-cpp)
ament_package()
