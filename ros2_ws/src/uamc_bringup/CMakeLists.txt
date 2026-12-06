cmake_minimum_required(VERSION 3.16)
project(uamc_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(uamc_interfaces REQUIRED)

add_executable(sim_adapter src/sim_adapter.cpp)
target_compile_features(sim_adapter PRIVATE cxx_std_17)
ament_target_dependencies(sim_adapter geometry_msgs nav_msgs rclcpp uamc_interfaces)

add_executable(session_monitor src/session_monitor.cpp)
target_compile_features(session_monitor PRIVATE cxx_std_17)
ament_target_dependencies(session_monitor rclcpp uamc_interfaces)

install(TARGETS sim_adapter session_monitor DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/score_practice scripts/score_basic DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(archive_test test/test_archive.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(basic_effective_session_test test/test_basic_effective_session.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/../uamc_sim)
  ament_add_pytest_test(basic_score_test test/test_score_basic.py)
  ament_add_pytest_test(scorer_regression_test test/test_scorer_regression.py)
  ament_add_pytest_test(effective_session_test test/test_effective_session.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(replay_launch_test test/test_replay_launch.py)
  ament_add_pytest_test(mission_authority_contract_test test/test_mission_authority_contract.py
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=83
    TIMEOUT 60)
endif()

ament_package()
