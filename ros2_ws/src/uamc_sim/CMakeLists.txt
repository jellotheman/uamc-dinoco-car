cmake_minimum_required(VERSION 3.8)
project(uamc_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

add_executable(owned_process src/owned_process.cpp)
target_compile_features(owned_process PRIVATE cxx_std_17)
install(TARGETS owned_process DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch urdf worlds DESTINATION share/${PROJECT_NAME})
ament_package()
