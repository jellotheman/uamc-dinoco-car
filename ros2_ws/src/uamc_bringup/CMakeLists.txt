cmake_minimum_required(VERSION 3.16)
project(uamc_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)
find_package(uamc_assessment REQUIRED)
find_package(uamc_interfaces REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(sim_adapter src/sim_adapter.cpp)
target_compile_features(sim_adapter PRIVATE cxx_std_17)
ament_target_dependencies(sim_adapter geometry_msgs nav_msgs rclcpp uamc_interfaces)

add_executable(session_monitor src/session_monitor.cpp)
target_compile_features(session_monitor PRIVATE cxx_std_17)
ament_target_dependencies(session_monitor rclcpp uamc_interfaces)

add_library(physical_adapter_lib STATIC
  src/physical_adapter/actuator_calibration.cpp
  src/physical_adapter/esp32_protocol.cpp
  src/physical_adapter/serial_transport.cpp
  src/physical_adapter/physical_adapter_core.cpp
)
target_include_directories(physical_adapter_lib PUBLIC src/physical_adapter)
target_compile_features(physical_adapter_lib PUBLIC cxx_std_17)
target_compile_options(physical_adapter_lib PRIVATE -Wall -Wextra)
target_link_libraries(physical_adapter_lib PUBLIC yaml-cpp::yaml-cpp Threads::Threads)

# Adapter parameters and message mapping from a ROS node (shared by physical_adapter and
# vehicle_link).
add_library(physical_adapter_ros_lib STATIC
  src/physical_adapter/physical_adapter_settings.cpp
  src/physical_adapter/physical_adapter_messages.cpp
)
target_include_directories(physical_adapter_ros_lib PUBLIC src/physical_adapter)
target_compile_features(physical_adapter_ros_lib PUBLIC cxx_std_17)
target_compile_options(physical_adapter_ros_lib PRIVATE -Wall -Wextra)
ament_target_dependencies(physical_adapter_ros_lib PUBLIC rclcpp uamc_interfaces)
target_link_libraries(physical_adapter_ros_lib PUBLIC physical_adapter_lib)

add_library(sensor_bridge_lib STATIC
  src/sensor_bridge/telemetry_decoder.cpp
  src/sensor_bridge/clock_mapper.cpp
  src/sensor_bridge/sensor_bridge_core.cpp
)
target_include_directories(sensor_bridge_lib PUBLIC src/sensor_bridge)
target_compile_features(sensor_bridge_lib PUBLIC cxx_std_17)
target_compile_options(sensor_bridge_lib PRIVATE -Wall -Wextra)
# The CRC lives in the A2 protocol module; do not duplicate it.
target_link_libraries(sensor_bridge_lib PUBLIC physical_adapter_lib)

add_library(sensor_bridge_node_lib STATIC
  src/sensor_bridge/sensor_bridge_engine.cpp
  src/sensor_bridge/sensor_bridge_node.cpp
)
target_include_directories(sensor_bridge_node_lib PUBLIC src/sensor_bridge)
target_compile_features(sensor_bridge_node_lib PUBLIC cxx_std_17)
target_compile_options(sensor_bridge_node_lib PRIVATE -Wall -Wextra)
ament_target_dependencies(sensor_bridge_node_lib PUBLIC
  diagnostic_msgs diagnostic_updater geometry_msgs rclcpp sensor_msgs uamc_interfaces)
target_link_libraries(sensor_bridge_node_lib PUBLIC sensor_bridge_lib)

add_executable(sensor_bridge src/sensor_bridge/sensor_bridge_main.cpp)
target_compile_features(sensor_bridge PRIVATE cxx_std_17)
target_compile_options(sensor_bridge PRIVATE -Wall -Wextra)
target_link_libraries(sensor_bridge sensor_bridge_node_lib)

add_library(scan_watchdog_lib STATIC src/scan_watchdog.cpp)
target_include_directories(scan_watchdog_lib PUBLIC src)
target_compile_features(scan_watchdog_lib PUBLIC cxx_std_17)
target_compile_options(scan_watchdog_lib PRIVATE -Wall -Wextra)
ament_target_dependencies(scan_watchdog_lib PUBLIC diagnostic_msgs diagnostic_updater rclcpp sensor_msgs)

add_executable(scan_watchdog src/scan_watchdog_main.cpp)
target_compile_features(scan_watchdog PRIVATE cxx_std_17)
target_compile_options(scan_watchdog PRIVATE -Wall -Wextra)
target_link_libraries(scan_watchdog scan_watchdog_lib)

add_executable(physical_adapter src/physical_adapter/physical_adapter_node.cpp)
target_compile_features(physical_adapter PRIVATE cxx_std_17)
target_compile_options(physical_adapter PRIVATE -Wall -Wextra)
ament_target_dependencies(physical_adapter rclcpp uamc_interfaces)
target_link_libraries(physical_adapter physical_adapter_ros_lib)

# One owner of the ESP32 port when the car may drive: the A2 transport and adapter core plus the
# A3 bridge, and /feedback/motion from the encoder.
add_library(vehicle_link_lib STATIC
  src/vehicle_link/motion_feedback.cpp
  src/vehicle_link/vehicle_link_node.cpp
)
target_include_directories(vehicle_link_lib PUBLIC src/vehicle_link)
target_compile_features(vehicle_link_lib PUBLIC cxx_std_17)
target_compile_options(vehicle_link_lib PRIVATE -Wall -Wextra)
ament_target_dependencies(vehicle_link_lib PUBLIC rclcpp uamc_interfaces)
target_link_libraries(vehicle_link_lib PUBLIC sensor_bridge_node_lib physical_adapter_ros_lib)

add_executable(vehicle_link src/vehicle_link/vehicle_link_main.cpp)
target_compile_features(vehicle_link PRIVATE cxx_std_17)
target_compile_options(vehicle_link PRIVATE -Wall -Wextra)
target_link_libraries(vehicle_link vehicle_link_lib)

# actuator_sweep (A6-phys T5): supervised raw-command sweep that owns the ESP32 port itself. Not in
# any launch file. calibration_check loads a calibration with the adapter's own loader.
add_library(actuator_sweep_lib STATIC
  src/actuator_sweep/sweep_plan.cpp
  src/actuator_sweep/sweep_safety.cpp
  src/actuator_sweep/sweep_profile.cpp
  src/actuator_sweep/sweep_recorder.cpp
  src/actuator_sweep/sweep_runner.cpp
  src/actuator_sweep/sweep_cli.cpp
)
target_include_directories(actuator_sweep_lib PUBLIC src/actuator_sweep)
target_compile_features(actuator_sweep_lib PUBLIC cxx_std_17)
target_compile_options(actuator_sweep_lib PRIVATE -Wall -Wextra)
target_link_libraries(actuator_sweep_lib PUBLIC sensor_bridge_lib physical_adapter_lib)

add_executable(actuator_sweep src/actuator_sweep/actuator_sweep_main.cpp)
target_compile_features(actuator_sweep PRIVATE cxx_std_17)
target_compile_options(actuator_sweep PRIVATE -Wall -Wextra)
ament_target_dependencies(actuator_sweep ament_index_cpp)
target_link_libraries(actuator_sweep actuator_sweep_lib)

add_executable(calibration_check src/actuator_sweep/calibration_check_main.cpp)
target_compile_features(calibration_check PRIVATE cxx_std_17)
target_compile_options(calibration_check PRIVATE -Wall -Wextra)
target_link_libraries(calibration_check actuator_sweep_lib)

add_library(sim_odom_relay_lib STATIC
  src/sim_odom_relay/odom_rebaser.cpp
  src/sim_odom_relay/odom_error.cpp
  src/sim_odom_relay/sim_odom_relay_node.cpp
)
target_include_directories(sim_odom_relay_lib PUBLIC src/sim_odom_relay)
target_compile_features(sim_odom_relay_lib PUBLIC cxx_std_17)
target_compile_options(sim_odom_relay_lib PRIVATE -Wall -Wextra)
ament_target_dependencies(sim_odom_relay_lib PUBLIC nav_msgs rclcpp tf2_ros geometry_msgs)
target_link_libraries(sim_odom_relay_lib PUBLIC uamc_assessment::uamc_assessment)

add_executable(sim_odom_relay src/sim_odom_relay/sim_odom_relay_main.cpp)
target_compile_features(sim_odom_relay PRIVATE cxx_std_17)
target_compile_options(sim_odom_relay PRIVATE -Wall -Wextra)
target_link_libraries(sim_odom_relay sim_odom_relay_lib)

install(TARGETS sim_odom_relay sim_adapter session_monitor physical_adapter sensor_bridge vehicle_link scan_watchdog actuator_sweep calibration_check DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/score_practice scripts/score_basic scripts/score_course scripts/score_signal scripts/score_roundabout scripts/score_parking scripts/score_intermediate scripts/tracker_benchmark
  scripts/camera_capture scripts/camera_intrinsics scripts/camera_mount scripts/actuator_fit
  scripts/car_probe scripts/run_control DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(tf2_msgs REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  # uamc_add_sharded_gtest: one test binary split into ctest entries (see the file's header).
  include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/uamc_sharded_gtest.cmake)
  ament_add_gtest(test_physical_adapter test/test_physical_adapter.cpp)
  if(TARGET test_physical_adapter)
    target_compile_features(test_physical_adapter PRIVATE cxx_std_17)
    target_compile_options(test_physical_adapter PRIVATE -Wall -Wextra)
    target_link_libraries(test_physical_adapter physical_adapter_lib util)
  endif()
  # Not SERIAL: the cases assert real-time windows (neutral within 450 ms of a stall, 10 Hz
  # resend, the 3 s arming neutral) that a busy machine can stretch, but they passed in every
  # parallel run (testspeed r3, j12, j16, r4), and test-ros.sh retries a failed shard alone.
  uamc_add_sharded_gtest(test_actuator_sweep SHARDS 14 TIMEOUT 300
    SOURCES test/test_actuator_sweep.cpp)
  if(TARGET test_actuator_sweep)
    target_compile_features(test_actuator_sweep PRIVATE cxx_std_17)
    target_compile_options(test_actuator_sweep PRIVATE -Wall -Wextra)
    target_compile_definitions(test_actuator_sweep PRIVATE
      ACTUATOR_SWEEP_PROFILE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/physical_vehicle.yaml")
    target_link_libraries(test_actuator_sweep actuator_sweep_lib util)
  endif()
  uamc_add_sharded_gtest(test_actuator_sweep_cli SHARDS 4 TIMEOUT 300
    SOURCES test/test_actuator_sweep_cli.cpp)
  if(TARGET test_actuator_sweep_cli)
    target_compile_features(test_actuator_sweep_cli PRIVATE cxx_std_17)
    target_compile_options(test_actuator_sweep_cli PRIVATE -Wall -Wextra)
    target_compile_definitions(test_actuator_sweep_cli PRIVATE
      ACTUATOR_SWEEP_PATH="$<TARGET_FILE:actuator_sweep>"
      BRINGUP_PACKAGE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
      ACTUATOR_SWEEP_PROFILE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/physical_vehicle.yaml")
    target_link_libraries(test_actuator_sweep_cli actuator_sweep_lib util)
    add_dependencies(test_actuator_sweep_cli actuator_sweep)
  endif()
  ament_add_gtest(test_actuator_fit_loader test/test_actuator_fit_loader.cpp TIMEOUT 300)
  if(TARGET test_actuator_fit_loader)
    target_compile_features(test_actuator_fit_loader PRIVATE cxx_std_17)
    target_compile_options(test_actuator_fit_loader PRIVATE -Wall -Wextra)
    target_compile_definitions(test_actuator_fit_loader PRIVATE
      ACTUATOR_FIT_SCRIPT="${CMAKE_CURRENT_SOURCE_DIR}/scripts/actuator_fit"
      ACTUATOR_SYNTHETIC_SCRIPT="${CMAKE_CURRENT_SOURCE_DIR}/test/actuator_synthetic.py"
      CALIBRATION_CHECK_PATH="$<TARGET_FILE:calibration_check>")
    target_link_libraries(test_actuator_fit_loader actuator_sweep_lib util)
    add_dependencies(test_actuator_fit_loader calibration_check)
  endif()
  ament_add_gtest(test_sensor_decoder test/test_sensor_decoder.cpp)
  if(TARGET test_sensor_decoder)
    target_compile_features(test_sensor_decoder PRIVATE cxx_std_17)
    target_compile_options(test_sensor_decoder PRIVATE -Wall -Wextra)
    target_compile_definitions(test_sensor_decoder PRIVATE
      SENSOR_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
    target_link_libraries(test_sensor_decoder sensor_bridge_lib)
  endif()
  ament_add_gtest(test_sensor_bridge_core test/test_sensor_bridge_core.cpp)
  if(TARGET test_sensor_bridge_core)
    target_compile_features(test_sensor_bridge_core PRIVATE cxx_std_17)
    target_compile_options(test_sensor_bridge_core PRIVATE -Wall -Wextra)
    target_link_libraries(test_sensor_bridge_core sensor_bridge_lib)
  endif()
  uamc_add_sharded_gtest(test_sensor_bridge_node SHARDS 4 ISOLATED TIMEOUT 120
    SOURCES test/test_sensor_bridge_node.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  if(TARGET test_sensor_bridge_node)
    target_compile_features(test_sensor_bridge_node PRIVATE cxx_std_17)
    target_compile_options(test_sensor_bridge_node PRIVATE -Wall -Wextra)
    target_link_libraries(test_sensor_bridge_node sensor_bridge_node_lib util)
  endif()
  ament_add_gtest(test_motion_feedback test/test_motion_feedback.cpp)
  if(TARGET test_motion_feedback)
    target_compile_features(test_motion_feedback PRIVATE cxx_std_17)
    target_compile_options(test_motion_feedback PRIVATE -Wall -Wextra)
    target_link_libraries(test_motion_feedback vehicle_link_lib)
  endif()
  uamc_add_sharded_gtest(test_vehicle_link SHARDS 3 ISOLATED TIMEOUT 180
    SOURCES test/test_vehicle_link.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  if(TARGET test_vehicle_link)
    target_compile_features(test_vehicle_link PRIVATE cxx_std_17)
    target_compile_options(test_vehicle_link PRIVATE -Wall -Wextra)
    target_link_libraries(test_vehicle_link vehicle_link_lib util)
  endif()
  ament_add_ros_isolated_gtest(test_scan_watchdog test/test_scan_watchdog.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 60)
  if(TARGET test_scan_watchdog)
    target_compile_features(test_scan_watchdog PRIVATE cxx_std_17)
    target_compile_options(test_scan_watchdog PRIVATE -Wall -Wextra)
    target_link_libraries(test_scan_watchdog scan_watchdog_lib)
  endif()
  ament_add_gtest(test_odom_rebaser test/test_odom_rebaser.cpp)
  if(TARGET test_odom_rebaser)
    target_compile_features(test_odom_rebaser PRIVATE cxx_std_17)
    target_compile_options(test_odom_rebaser PRIVATE -Wall -Wextra)
    target_link_libraries(test_odom_rebaser sim_odom_relay_lib)
  endif()
  ament_add_ros_isolated_gtest(test_sim_odom_relay test/test_sim_odom_relay.cpp
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 60)
  if(TARGET test_sim_odom_relay)
    target_compile_features(test_sim_odom_relay PRIVATE cxx_std_17)
    target_compile_options(test_sim_odom_relay PRIVATE -Wall -Wextra)
    target_link_libraries(test_sim_odom_relay sim_odom_relay_lib)
    ament_target_dependencies(test_sim_odom_relay tf2_msgs)
  endif()
  ament_add_pytest_test(physical_profile_test test/test_physical_profile.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(steering_limits_test test/test_steering_limits.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(actuator_fit_test test/test_actuator_fit.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/test
    TIMEOUT 600)
  ament_add_pytest_test(camera_calibration_test test/test_camera_calibration.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  uamc_add_sharded_pytest(camera_tools_test test/test_camera_tools.py SHARDS 3 TIMEOUT 300
    PYTHONPATH_DIRS ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/test)
  ament_add_pytest_test(run_control_test test/test_run_control.py)
  # car_probe against synthetic publishers (an isolated ROS domain) and the Pi shell scripts.
  ament_add_ros_isolated_pytest_test(car_probe_test test/test_car_probe.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR} TIMEOUT 180)
  ament_add_pytest_test(pi_scripts_test test/test_pi_scripts.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  # Runs the three scripts; camera_capture talks to a test publisher, so the domain is pinned.
  ament_add_ros_isolated_pytest_test(camera_scripts_test test/test_camera_scripts.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/test
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 300)
  ament_add_pytest_test(physical_sensors_launch_test test/test_physical_sensors_launch.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/../uamc_sim)
  # The physical practice graph; it runs the installed calibration_check and the fitter script.
  ament_add_pytest_test(physical_practice_launch_test test/test_physical_practice_launch.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/test:${CMAKE_CURRENT_SOURCE_DIR}/../uamc_sim
    TIMEOUT 300)
  ament_add_ros_isolated_pytest_test(ekf_synthetic_test test/test_ekf_synthetic.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/../uamc_sim
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 240)
  ament_add_ros_isolated_pytest_test(costmap_synthetic_test test/test_costmap_synthetic.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/../uamc_sim
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 240)
  # Runs the Nav2 host on trackers.yaml on an isolated ROS domain (checked by the test).
  ament_add_ros_isolated_pytest_test(trackers_config_test test/test_trackers_config.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 120)
  ament_add_pytest_test(route_reference_config_test test/test_route_reference_config.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(topics_test test/test_topics.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/../uamc_sim)
  ament_add_pytest_test(sensor_decoder_fixture_test test/test_sensor_decoder_fixture.py)
  ament_add_pytest_test(archive_test test/test_archive.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(basic_effective_session_test test/test_basic_effective_session.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${CMAKE_CURRENT_SOURCE_DIR}/../uamc_sim)
  ament_add_pytest_test(observation_session_test test/test_observation_session.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(task_registry_test test/test_task_registry.py)
  ament_add_pytest_test(course_task_setup_test test/test_course_task_setup.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 600)
  ament_add_pytest_test(basic_score_test test/test_score_basic.py)
  ament_add_pytest_test(legacy_scene_test test/test_legacy_scene.py)
  ament_add_pytest_test(scorer_core_test test/test_scorer_core.py)
  ament_add_pytest_test(signal_events_test test/test_signal_events.py)
  ament_add_pytest_test(roundabout_events_test test/test_roundabout_events.py)
  ament_add_pytest_test(parking_events_test test/test_parking_events.py)
  ament_add_pytest_test(crosswalk_events_test test/test_crosswalk_events.py)
  ament_add_pytest_test(route_events_test test/test_route_events.py)
  ament_add_pytest_test(scorer_regression_test test/test_scorer_regression.py)
  ament_add_pytest_test(tracker_benchmark_test test/test_tracker_benchmark.py)
  uamc_add_sharded_pytest(effective_session_test test/test_effective_session.py SHARDS 4
    PYTHONPATH_DIRS ${CMAKE_CURRENT_SOURCE_DIR})
  ament_add_pytest_test(replay_launch_test test/test_replay_launch.py)
  ament_add_ros_isolated_pytest_test(mission_authority_contract_test test/test_mission_authority_contract.py
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 60)
  # RUN_SERIAL: wall-clock windows (freshness, stale-lane limits) and a filter paced by real
  # time (its odometry rate and covariance growth are checked against the clock). Not run
  # beside other tests of this package, whatever -j says.
  set_tests_properties(mission_authority_contract_test ekf_synthetic_test
    PROPERTIES RUN_SERIAL TRUE)

  # Physical-car tests (A6-phys): the ESP32 adapter, sensor decoding and bridge, vehicle link,
  # motion feedback, actuator sweep and the car probe -- code only the Raspberry Pi runs. Their
  # waits are the car's real safety timings, so they are slow. Labelled `car`: test-ros.sh skips
  # them unless --with-car (run when this code or the firmware protocol changes, and before a
  # physical trial).
  get_property(uamc_bringup_tests DIRECTORY PROPERTY TESTS)
  foreach(uamc_test IN LISTS uamc_bringup_tests)
    if(uamc_test MATCHES "^(test_physical_adapter|test_actuator_sweep|test_actuator_sweep_cli|test_actuator_fit_loader|test_sensor_decoder|test_sensor_bridge_core|test_sensor_bridge_node|test_motion_feedback|test_vehicle_link|car_probe_test)(_shard[0-9]+)?$")
      set_property(TEST ${uamc_test} APPEND PROPERTY LABELS car)
    endif()
  endforeach()
endif()

ament_package()
