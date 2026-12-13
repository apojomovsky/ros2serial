# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The C++ layer mutation harness: the runtime, action and service sources
# over the core with the Unity binaries that drive them, so the nightly
# mutation run needs no ROS. The same feature set as the layer's own host
# build (cpp/CMakeLists.txt), so the mutants meet the same protocol. Built
# with the Mull frontend flags on the cmake command line, like the core in
# run-mutation.sh.
cmake_minimum_required(VERSION 3.22)
project(r2s_cpp_mutation_harness LANGUAGES C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

get_filename_component(R2S_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(R2S_CPP_DIR "${R2S_REPO_ROOT}/cpp")
set(R2S_CORE_DIR "${R2S_REPO_ROOT}/core")
set(R2S_GEN_DIR "${R2S_REPO_ROOT}/gen")

find_package(Python3 REQUIRED COMPONENTS Interpreter)

add_compile_definitions(R2S_TESTING)
add_compile_definitions(R2S_MAX_FRAME=512)
add_compile_definitions(R2S_WITH_CODEC R2S_MAX_NEST=4 R2S_WITH_LOG R2S_WITH_TIME R2S_WITH_ACTIONS R2S_WITH_SERVICES R2S_WITH_PARAMS)

file(GLOB R2S_CORE_SOURCES CONFIGURE_DEPENDS "${R2S_CORE_DIR}/src/*.c")
add_library(r2s_core STATIC ${R2S_CORE_SOURCES})
target_include_directories(r2s_core PUBLIC "${R2S_CORE_DIR}/include")

add_library(r2s_runtime STATIC
  "${R2S_CPP_DIR}/src/runtime.cpp"
  "${R2S_CPP_DIR}/src/action.cpp"
  "${R2S_CPP_DIR}/src/service.cpp")
target_include_directories(r2s_runtime PUBLIC "${R2S_CPP_DIR}/include")
target_link_libraries(r2s_runtime PUBLIC r2s_core)

add_library(unity STATIC "${R2S_CORE_DIR}/tests/vendor/unity/unity.c")
target_include_directories(unity SYSTEM PUBLIC "${R2S_CORE_DIR}/tests/vendor/unity")

add_library(r2s_cpp_test_support STATIC
  "${R2S_CORE_DIR}/tests/support/bytes.c"
  "${R2S_CORE_DIR}/tests/support/fake_port.c"
  "${R2S_CORE_DIR}/tests/support/fake_port_unity.c"
  "${R2S_CORE_DIR}/tests/support/frames.c"
  "${R2S_CORE_DIR}/tests/support/handwritten.c"
  "${R2S_CORE_DIR}/tests/support/rcobs.c")
target_include_directories(r2s_cpp_test_support PUBLIC "${R2S_CORE_DIR}/tests/support")
target_link_libraries(r2s_cpp_test_support PUBLIC unity r2s_core)
target_sources(r2s_cpp_test_support INTERFACE "${R2S_CPP_DIR}/tests/support/hooks.cpp")

# The bundled tables the static test announces: the pinned generator
# output, so the test speaks the tables the Arduino library ships.
add_library(r2s_bundled STATIC "${R2S_GEN_DIR}/tests/golden/bundle/r2s_bundled.c")
target_include_directories(r2s_bundled PUBLIC "${R2S_CPP_DIR}/include")
target_link_libraries(r2s_bundled PUBLIC r2s_core)

set(R2S_RUNNER_TOOL "${R2S_REPO_ROOT}/tools/unity_runner.py")

enable_testing()

function(r2s_cpp_unit_test source)
  get_filename_component(name "${source}" NAME_WE)
  set(runner "${CMAKE_CURRENT_BINARY_DIR}/${name}_runner.cpp")
  add_custom_command(
    OUTPUT "${runner}"
    COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" tests "${R2S_CPP_DIR}/${source}" "${runner}"
    DEPENDS "${R2S_CPP_DIR}/${source}" "${R2S_RUNNER_TOOL}"
    VERBATIM)
  add_executable(${name} "${R2S_CPP_DIR}/${source}" "${runner}")
  target_link_libraries(${name} PRIVATE r2s_cpp_test_support ${ARGN})
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${R2S_CPP_DIR}/${source}")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${R2S_RUNNER_TOOL}" names "${R2S_CPP_DIR}/${source}"
    OUTPUT_VARIABLE test_functions OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
  string(REPLACE "\n" ";" test_functions "${test_functions}")
  foreach(fn ${test_functions})
    add_test(NAME ${name}.${fn} COMMAND ${name} ${fn})
  endforeach()
endfunction()

r2s_cpp_unit_test(tests/test_runtime.cpp r2s_runtime)
r2s_cpp_unit_test(tests/test_bool.cpp r2s_runtime r2s_bundled)
r2s_cpp_unit_test(tests/test_time.cpp r2s_runtime)
r2s_cpp_unit_test(tests/test_action.cpp r2s_runtime)
r2s_cpp_unit_test(tests/test_service.cpp r2s_runtime r2s_bundled)
r2s_cpp_unit_test(tests/test_static.cpp r2s_bundled r2s_runtime)
