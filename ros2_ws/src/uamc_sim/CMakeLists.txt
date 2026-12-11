cmake_minimum_required(VERSION 3.8)
project(uamc_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(uamc_assessment REQUIRED)
find_package(uamc_course REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_sim_guard REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(owned_process src/owned_process.cpp)
target_compile_features(owned_process PRIVATE cxx_std_17)
install(TARGETS owned_process DESTINATION lib/${PROJECT_NAME})

# Sim-only truth observer (D11): the core is ROS-free apart from message constants, the node
# refuses to start outside a simulation session (uamc_sim_guard).
add_library(truth_observer_lib STATIC src/truth_observer.cpp)
target_include_directories(truth_observer_lib PUBLIC include)
target_compile_features(truth_observer_lib PUBLIC cxx_std_17)
target_compile_options(truth_observer_lib PRIVATE -Wall -Wextra)
set_target_properties(truth_observer_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(truth_observer_lib PUBLIC uamc_assessment uamc_interfaces)
target_link_libraries(truth_observer_lib PUBLIC uamc_course::uamc_course yaml-cpp::yaml-cpp)

add_executable(truth_observer src/truth_observer_node.cpp)
target_compile_options(truth_observer PRIVATE -Wall -Wextra)
ament_target_dependencies(truth_observer geometry_msgs rclcpp)
target_link_libraries(truth_observer truth_observer_lib uamc_sim_guard::uamc_sim_guard)
install(TARGETS truth_observer DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch urdf worlds textures DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/light_scheduler DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(course_world_test test/test_course_world.py)
  ament_add_pytest_test(light_schedule_test test/test_light_schedule.py)
  ament_add_pytest_test(course_export_test test/test_course_export.py)
  ament_add_pytest_test(truth_config_test test/test_truth_config.py)
  ament_add_pytest_test(sign_art_test test/test_sign_art.py)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(truth_observer_test test/test_truth_observer.cpp)
  target_link_libraries(truth_observer_test truth_observer_lib)
  target_compile_definitions(truth_observer_test PRIVATE
    UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data"
    UAMC_SIM_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
endif()
ament_package()
