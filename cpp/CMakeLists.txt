# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The C++ layer's host test build: the runtime API over the core and the
# fake port. scripts/cpp-test.sh configures one build per CI configuration.
cmake_minimum_required(VERSION 3.22)
project(r2s_cpp LANGUAGES C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
# The host suite runs at C++11 and C++17, so the layer stays clean under
# both standards the hosts use. The board toolchain keeps its own default.
set(R2S_CXX_STANDARD "11" CACHE STRING "C++ standard for the host tests")
set(CMAKE_CXX_STANDARD "${R2S_CXX_STANDARD}")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(ament_cmake QUIET)
set(R2S_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

# The ROS package surface: r2s-gen stages the installed C++ layer when it
# assembles an Arduino library. The host tests below stay checkout-only.
install(DIRECTORY include/r2s/ DESTINATION share/${PROJECT_NAME}/cpp/include/r2s)
install(DIRECTORY src/ DESTINATION share/${PROJECT_NAME}/cpp/src)
if(ament_cmake_FOUND)
  ament_package()
endif()

# An isolated package build (bloom) has no checkout siblings: the host tests
# build the core, the test support and the generator goldens in, so they stay
# out and the package still configures. CI always builds from a checkout.
if(NOT EXISTS "${R2S_REPO_ROOT}/core/src/crc.c" OR
   NOT EXISTS "${R2S_REPO_ROOT}/tools/unity_runner.py" OR
   NOT EXISTS "${R2S_REPO_ROOT}/gen/tests/golden/bundle/r2s_bundled.c")
  message(STATUS "cpp: no checkout siblings; skipping the host tests")
  return()
endif()

add_compile_definitions(R2S_TESTING)
# A frame limit above 254, as in the core's host tests, so the params and
# services channels name the frame limit their DECLARE checks use.
# Firmware takes the value from the generated configuration.
add_compile_definitions(R2S_MAX_FRAME=512)
# The same feature set the core's host tests use, so the runtime speaks the
# same protocol there as on a board, plus the actions, services and
# parameters channels the layer implements. The stack holds the deepest
# bundled closure: a stamp in a header in a stamped transform in a TFMessage.
add_compile_definitions(R2S_WITH_CODEC R2S_MAX_NEST=4 R2S_WITH_LOG R2S_WITH_TIME R2S_WITH_ACTIONS R2S_WITH_SERVICES R2S_WITH_PARAMS)

# R2S_WERROR=ON turns warnings into errors. It stays OFF by default so the
# ROS build farm and users build with warnings on; our own CI passes
# R2S_WERROR=ON, so a new warning from our code still fails a pull request.
option(R2S_WERROR "Treat compiler warnings as errors" OFF)
set(R2S_WERROR_FLAG "")
if(R2S_WERROR)
  set(R2S_WERROR_FLAG -Werror)
endif()
set(R2S_WARNINGS -pedantic -Wall -Wextra ${R2S_WERROR_FLAG} -Wconversion -Wshadow -Wundef)

option(R2S_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
if(R2S_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

option(R2S_COVERAGE "Build with line and branch coverage instrumentation" OFF)
if(R2S_COVERAGE)
  add_compile_options(--coverage -O0)
  add_link_options(--coverage)
endif()

# The core, the runtime layer and the fake port. The handwritten dispatch of
# the core's tests stays out: the runtime brings its own, and two of them
# would collide.
file(GLOB R2S_CORE_SOURCES CONFIGURE_DEPENDS "${R2S_REPO_ROOT}/core/src/*.c")
add_library(r2s_core STATIC ${R2S_CORE_SOURCES})
target_include_directories(r2s_core PUBLIC "${R2S_REPO_ROOT}/core/include")
target_compile_options(r2s_core PRIVATE ${R2S_WARNINGS})

add_library(r2s_runtime STATIC src/runtime.cpp src/action.cpp src/service.cpp)
target_include_directories(r2s_runtime PUBLIC include)
target_compile_options(r2s_runtime PRIVATE ${R2S_WARNINGS})
target_link_libraries(r2s_runtime PUBLIC r2s_core)

enable_testing()

# The test support: the fake port, the frame helpers and Unity. The
# dispatch stub of the core's tests is left out, since the runtime
# provides the dispatch the core calls.
add_library(unity STATIC "${R2S_REPO_ROOT}/core/tests/vendor/unity/unity.c")
target_include_directories(unity SYSTEM PUBLIC "${R2S_REPO_ROOT}/core/tests/vendor/unity")

add_library(r2s_cpp_test_support STATIC
            "${R2S_REPO_ROOT}/core/tests/support/bytes.c"
            "${R2S_REPO_ROOT}/core/tests/support/fake_port.c"
            "${R2S_REPO_ROOT}/core/tests/support/fake_port_unity.c"
            "${R2S_REPO_ROOT}/core/tests/support/frames.c"
            "${R2S_REPO_ROOT}/core/tests/support/handwritten.c"
            "${R2S_REPO_ROOT}/core/tests/support/rcobs.c")
target_include_directories(r2s_cpp_test_support PUBLIC "${R2S_REPO_ROOT}/core/tests/support")
target_compile_options(r2s_cpp_test_support PRIVATE ${R2S_WARNINGS})
target_link_libraries(r2s_cpp_test_support PUBLIC unity r2s_core)
# Unity calls setUp and tearDown, so they are linked as an object, not from
# an archive. This layer's hooks reset the runtime registry too, which the
# core's own hooks do not know about.
target_sources(r2s_cpp_test_support INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/tests/support/hooks.cpp")

set(R2S_RUNNER_TOOL "${R2S_REPO_ROOT}/tools/unity_runner.py")

# One test executable per test source, with a runner the tool generates.
function(r2s_cpp_unit_test source)
  get_filename_component(name "${source}" NAME_WE)
  # The runner is C++, so it declares the test functions with the same
  # linkage the C++ test file defines them with.
  set(runner "${CMAKE_CURRENT_BINARY_DIR}/${name}_runner.cpp")
  add_custom_command(
    OUTPUT "${runner}"
    COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" tests "${CMAKE_CURRENT_SOURCE_DIR}/${source}" "${runner}"
    DEPENDS "${source}" "${R2S_RUNNER_TOOL}"
    VERBATIM)
  add_executable(${name} "${source}" "${runner}")
  target_compile_options(${name} PRIVATE ${R2S_WARNINGS})
  # Extra libraries per test: the runtime tests need the registry the hooks
  # reset, and the static test links it too for the same resets. The two
  # layers keep distinct symbols through their inline namespaces, so one
  # binary carries both.
  target_link_libraries(${name} PRIVATE r2s_cpp_test_support ${ARGN})
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/${source}")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${R2S_RUNNER_TOOL}" names "${CMAKE_CURRENT_SOURCE_DIR}/${source}"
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

# The bundled tables the static test announces: the pinned generator output,
# so the test speaks the tables the Arduino library ships. The frozen header
# in include/ is identical to that output, so the C file compiles against it.
add_library(r2s_bundled STATIC "${R2S_REPO_ROOT}/gen/tests/golden/bundle/r2s_bundled.c")
target_include_directories(r2s_bundled PUBLIC include)
target_compile_options(r2s_bundled PRIVATE ${R2S_WARNINGS})
target_link_libraries(r2s_bundled PUBLIC r2s_core)

# The static test resets the action registry through the shared hooks, so it
# links the runtime library for the reset beside the bundled tables.
r2s_cpp_unit_test(tests/test_static.cpp r2s_bundled r2s_runtime)

# The static/runtime link probe: a static sketch translation unit with the
# runtime sources as objects, built once at -O0 and once at -Og. The
# inliner leaves the static inline members for the linker at those levels,
# which is where the runtime's strong symbols used to replace them. Each
# binary spins a static node and asserts the session bound the static list,
# so the boot HELLO announces its count.
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${R2S_RUNNER_TOOL}" names "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_static_link.cpp"
  OUTPUT_VARIABLE R2S_STATIC_LINK_TESTS OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
string(REPLACE "\n" ";" R2S_STATIC_LINK_TESTS "${R2S_STATIC_LINK_TESTS}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_static_link.cpp")
foreach(opt O0 Og)
  # The coverage build instruments every object it compiles, and gcovr keeps
  # a separate record per optimization graph: the -Og copy of the runtime
  # sources would report its own untaken arcs beside the measured ones. The
  # probe still builds and runs in every other configuration.
  if(R2S_COVERAGE AND opt STREQUAL "Og")
    continue()
  endif()
  set(link_target test_static_link_${opt})
  set(link_runner "${CMAKE_CURRENT_BINARY_DIR}/${link_target}_runner.cpp")
  add_custom_command(
    OUTPUT "${link_runner}"
    COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" tests "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_static_link.cpp" "${link_runner}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_static_link.cpp" "${R2S_RUNNER_TOOL}"
    VERBATIM)
  add_executable(${link_target} tests/test_static_link.cpp "${link_runner}" src/runtime.cpp src/action.cpp src/service.cpp)
  target_compile_options(${link_target} PRIVATE ${R2S_WARNINGS} -${opt})
  target_include_directories(${link_target} PRIVATE include)
  target_link_libraries(${link_target} PRIVATE r2s_cpp_test_support r2s_bundled)
  foreach(fn ${R2S_STATIC_LINK_TESTS})
    add_test(NAME ${link_target}.${fn} COMMAND ${link_target} ${fn})
  endforeach()
endforeach()

# The init-order probe: the node and the publisher live in separate
# translation units, linked once in each order. Registration reaches only
# the zero-initialized registry, so either order announces the publisher;
# the shared hooks stay out, since their registry reset would erase what
# the static constructors registered.
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${R2S_RUNNER_TOOL}" names "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_init_order.cpp"
  OUTPUT_VARIABLE R2S_INIT_ORDER_TESTS OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
string(REPLACE "\n" ";" R2S_INIT_ORDER_TESTS "${R2S_INIT_ORDER_TESTS}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_init_order.cpp")
foreach(order node_first pub_first)
  set(link_target test_init_order_${order})
  set(link_runner "${CMAKE_CURRENT_BINARY_DIR}/${link_target}_runner.cpp")
  add_custom_command(
    OUTPUT "${link_runner}"
    COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" tests "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_init_order.cpp" "${link_runner}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_init_order.cpp" "${R2S_RUNNER_TOOL}"
    VERBATIM)
  if(order STREQUAL "node_first")
    set(order_sources tests/init_order_node.cpp tests/init_order_pub.cpp)
  else()
    set(order_sources tests/init_order_pub.cpp tests/init_order_node.cpp)
  endif()
  add_executable(${link_target} tests/test_init_order.cpp ${order_sources} "${link_runner}"
    "${R2S_REPO_ROOT}/core/tests/support/fake_port.c"
    "${R2S_REPO_ROOT}/core/tests/support/fake_port_unity.c"
    "${R2S_REPO_ROOT}/core/tests/support/bytes.c")
  target_compile_options(${link_target} PRIVATE ${R2S_WARNINGS})
  target_include_directories(${link_target} PRIVATE "${R2S_REPO_ROOT}/core/tests/support")
  target_link_libraries(${link_target} PRIVATE unity r2s_core r2s_runtime r2s_bundled)
  foreach(fn ${R2S_INIT_ORDER_TESTS})
    add_test(NAME ${link_target}.${fn} COMMAND ${link_target} ${fn})
  endforeach()
endforeach()
