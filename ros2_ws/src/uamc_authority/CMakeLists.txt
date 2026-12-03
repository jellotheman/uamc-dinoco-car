cmake_minimum_required(VERSION 3.16)
project(uamc_authority LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(uamc_perception REQUIRED)

add_executable(motion_authority src/motion_authority.cpp)
ament_target_dependencies(motion_authority rclcpp sensor_msgs uamc_interfaces)
target_link_libraries(motion_authority uamc_perception::sample)

install(TARGETS motion_authority DESTINATION lib/${PROJECT_NAME})
ament_package()
