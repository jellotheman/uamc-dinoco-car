# Test helper shared by the uamc_ packages (include it from a package's CMakeLists.txt inside
# `if(BUILD_TESTING)`; this directory is not a ROS package).
#
# uamc_add_sharded_gtest(<name> SHARDS <n> SOURCES <files...> [ISOLATED] [SERIAL] [TIMEOUT <s>]
#                        [ENV <VAR=value...>])
#
# Builds one gtest executable <name> and registers <n> ctest entries <name>_shard0 ..., each
# running a disjoint slice of its cases through GoogleTest's own sharding (environment variables
# GTEST_TOTAL_SHARDS and GTEST_SHARD_INDEX, see
# https://google.github.io/googletest/advanced.html#sharding-tests). Together the shards run
# every case exactly once, so a case added later is picked up with no list to maintain, and
# `ctest -j` runs the slices side by side. Each slice writes its own gtest result file.
#
# ISOLATED runs each slice under ament_cmake_ros's run_test_isolated.py, which picks a free
# ROS_DOMAIN_ID per test process (the mechanism rclcpp's own tests use through
# ament_add_ros_isolated_gtest), so slices that start ROS nodes never meet. Do not also pin
# ROS_DOMAIN_ID in ENV: the runner keeps a domain that is already set.
#
# SERIAL sets RUN_SERIAL on every slice: ctest then runs each slice alone, never beside another
# test of the same package. Use it, with a comment at the call site, for tests whose assertions
# are real-time windows. (Packages are still tested side by side by colcon.)
#
# The caller links libraries and sets compile options on the target <name> afterwards.
# Where uamc_pytest_shard.py lives (this file's directory, fixed when the file is included).
set(UAMC_SHARD_PLUGIN_DIR "${CMAKE_CURRENT_LIST_DIR}")

function(uamc_add_sharded_gtest name)
  cmake_parse_arguments(ARG "ISOLATED;SERIAL" "SHARDS;TIMEOUT" "SOURCES;ENV" ${ARGN})
  if(NOT ARG_SHARDS OR NOT ARG_SOURCES)
    message(FATAL_ERROR "uamc_add_sharded_gtest(${name}) needs SHARDS and SOURCES")
  endif()
  ament_add_gtest_executable(${name} ${ARG_SOURCES})
  if(NOT TARGET ${name})
    return()
  endif()
  set(runner_args)
  if(ARG_ISOLATED)
    find_package(ament_cmake_ros REQUIRED)
    set(runner_args RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
  endif()
  set(timeout_args)
  if(ARG_TIMEOUT)
    set(timeout_args TIMEOUT ${ARG_TIMEOUT})
  endif()
  math(EXPR last "${ARG_SHARDS} - 1")
  foreach(index RANGE ${last})
    ament_add_gtest_test(${name}
      TEST_NAME ${name}_shard${index}
      ${runner_args} ${timeout_args}
      ENV ${ARG_ENV} GTEST_TOTAL_SHARDS=${ARG_SHARDS} GTEST_SHARD_INDEX=${index})
    if(ARG_SERIAL)
      set_tests_properties(${name}_shard${index} PROPERTIES RUN_SERIAL TRUE)
    endif()
  endforeach()
endfunction()

# uamc_add_sharded_pytest(<name> <path> SHARDS <n> [ISOLATED] [SERIAL] [TIMEOUT <s>]
#                         [PYTHONPATH_DIRS <dir...>] [ENV <VAR=value...>])
#
# The pytest counterpart: registers <n> ctest entries <name>_shard0 ... that each run one slice
# of the cases in <path> (see uamc_pytest_shard.py). Slices write their own xunit files.
# ISOLATED has the same meaning as for uamc_add_sharded_gtest. The slices run in separate
# processes, so module-scoped fixtures are set up once per slice.
function(uamc_add_sharded_pytest name path)
  cmake_parse_arguments(ARG "ISOLATED;SERIAL" "SHARDS;TIMEOUT" "ENV;PYTHONPATH_DIRS" ${ARGN})
  if(NOT ARG_SHARDS)
    message(FATAL_ERROR "uamc_add_sharded_pytest(${name}) needs SHARDS")
  endif()
  set(runner_args)
  if(ARG_ISOLATED)
    find_package(ament_cmake_ros REQUIRED)
    set(runner_args RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
  endif()
  set(timeout_args)
  if(ARG_TIMEOUT)
    set(timeout_args TIMEOUT ${ARG_TIMEOUT})
  endif()
  # PYTHONPATH is appended to, as ament_add_pytest_test's APPEND_ENV does; the shard plugin's
  # directory comes first.
  set(python_path "${UAMC_SHARD_PLUGIN_DIR}")
  foreach(dir IN LISTS ARG_PYTHONPATH_DIRS)
    string(APPEND python_path ":${dir}")
  endforeach()
  math(EXPR last "${ARG_SHARDS} - 1")
  foreach(index RANGE ${last})
    ament_add_pytest_test(${name}_shard${index} ${path}
      ${runner_args} ${timeout_args}
      APPEND_ENV PYTHONPATH=${python_path}
      ENV ${ARG_ENV} PYTEST_ADDOPTS=-puamc_pytest_shard
        UAMC_PYTEST_SHARDS=${ARG_SHARDS} UAMC_PYTEST_SHARD_INDEX=${index})
    if(ARG_SERIAL)
      set_tests_properties(${name}_shard${index} PROPERTIES RUN_SERIAL TRUE)
    endif()
  endforeach()
endfunction()
