cmake_minimum_required(VERSION 3.8)
project(uamc_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

add_executable(owned_process src/owned_process.cpp)
target_compile_features(owned_process PRIVATE cxx_std_17)
install(TARGETS owned_process DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch urdf worlds textures DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/light_scheduler DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(course_world_test test/test_course_world.py)
  ament_add_pytest_test(light_schedule_test test/test_light_schedule.py)
  ament_add_pytest_test(course_export_test test/test_course_export.py)
endif()
ament_package()
