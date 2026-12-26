# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

cmake_minimum_required(VERSION 3.16)
project(r2s_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_CXX_STANDARD_REQUIRED)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

option(R2S_SANITIZE "Build with sanitizers: ON for AddressSanitizer and UndefinedBehaviorSanitizer, thread for ThreadSanitizer" OFF)
if(R2S_SANITIZE STREQUAL "thread")
  # ThreadSanitizer shares no runtime with the address build, so the TSan
  # bridge leg configures this tree separately (scripts/bridge-test.sh).
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer)
  add_link_options(-fsanitize=thread)
elseif(R2S_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

option(R2S_BRIDGE_FUZZ "Build the bridge libFuzzer targets (needs Clang)" OFF)
if(R2S_BRIDGE_FUZZ)
  if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang" OR NOT CMAKE_C_COMPILER_ID MATCHES "Clang")
    message(FATAL_ERROR "R2S_BRIDGE_FUZZ needs Clang for C and C++")
  endif()
  add_compile_options(-fsanitize=fuzzer-no-link,address,undefined
    -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

# R2S_WERROR=ON turns warnings into errors. It stays OFF by default so the
# ROS build farm and users build with warnings on; our own CI passes
# R2S_WERROR=ON, so a new warning from our code still fails a pull request.
option(R2S_WERROR "Treat compiler warnings as errors" OFF)
set(R2S_WERROR_FLAG "")
if(R2S_WERROR)
  set(R2S_WERROR_FLAG -Werror)
endif()
set(R2S_BRIDGE_WARNINGS -Wall -Wextra -Wpedantic ${R2S_WERROR_FLAG})

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(r2s_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl_action REQUIRED)
find_package(rmw REQUIRED)
find_package(rosidl_runtime_cpp REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)

add_library(r2s_bridge_component SHARED
  src/action_types.cpp
  src/server_waker.cpp
  src/bridge.cpp
  src/converter.cpp
  src/core_port.cpp
  src/diagnostics.cpp
  src/framing.cpp
  src/link_waitable.cpp
  src/ros_clock.cpp
  src/router.cpp
  src/sanitize.cpp
  src/scheduler.cpp
  src/service_types.cpp
  src/session.cpp
  src/termios_transport.cpp
  src/time_sync.cpp
  src/type_support.cpp
  src/verdict_cache.cpp
  src/wire_reader.cpp)
target_include_directories(r2s_bridge_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(r2s_bridge_component PUBLIC
  action_msgs::action_msgs__rosidl_typesupport_cpp
  rclcpp::rclcpp
  rclcpp_components::component
  diagnostic_msgs::diagnostic_msgs__rosidl_typesupport_cpp
  rcl_action::rcl_action
  rmw::rmw
  rosidl_runtime_cpp::rosidl_runtime_cpp
  rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp)
target_compile_options(r2s_bridge_component PRIVATE ${R2S_BRIDGE_WARNINGS})

# The core's framer, rCOBS and CRC come from the installed r2s_core package,
# so the bridge and the MCU share one framing implementation
# (docs/00-design.md, Code reuse between MCU and host). The host's maximum
# decoded frame is 65277 and is not announced (FRM-10). One bridge process
# serves up to 16 serial links, each with its own framer instance (#122);
# the MCU keeps the default of one link. Both values ride in as usage
# requirements of the framing library.
target_link_libraries(r2s_bridge_component PUBLIC r2s_core::r2s_core_framing)
rclcpp_components_register_nodes(r2s_bridge_component "r2s_bridge::Bridge")

add_executable(bridge src/main.cpp)
target_link_libraries(bridge PRIVATE r2s_bridge_component)
target_compile_options(bridge PRIVATE ${R2S_BRIDGE_WARNINGS})

install(TARGETS r2s_bridge_component
  EXPORT export_r2s_bridge
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS bridge RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(R2S_BRIDGE_FUZZ)
  # Clang warns on the selectively used constexpr constants gcc accepts;
  # after the component's own -Wall, so the suppression wins. The framing
  # library arrives prebuilt from r2s_core, so only the component needs it.
  target_compile_options(r2s_bridge_component PRIVATE -Wno-unused-const-variable)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(tf2_msgs REQUIRED)

  add_executable(fuzz_bridge_session
    fuzz/fuzz_bridge_session.cpp
    test/support/fake_transport.cpp
    test/support/manual_clock.cpp)
  target_include_directories(fuzz_bridge_session PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test/support)
  target_link_libraries(fuzz_bridge_session
    r2s_bridge_component r2s_core::r2s_core_framing)
  target_compile_options(fuzz_bridge_session PRIVATE ${R2S_BRIDGE_WARNINGS})
  target_link_options(fuzz_bridge_session PRIVATE -fsanitize=fuzzer,address,undefined)

  add_executable(fuzz_bridge_router
    fuzz/fuzz_bridge_router.cpp
    test/support/fake_transport.cpp
    test/support/manual_clock.cpp)
  target_include_directories(fuzz_bridge_router PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test/support)
  target_link_libraries(fuzz_bridge_router
    r2s_bridge_component r2s_core::r2s_core_framing)
  target_compile_options(fuzz_bridge_router PRIVATE ${R2S_BRIDGE_WARNINGS})
  target_link_options(fuzz_bridge_router PRIVATE -fsanitize=fuzzer,address,undefined)

  add_executable(bridge_seed_probe
    fuzz/bridge_seed_probe.cpp
    test/support/fake_transport.cpp
    test/support/manual_clock.cpp)
  target_include_directories(bridge_seed_probe PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test/support)
  target_link_libraries(bridge_seed_probe
    r2s_bridge_component
    r2s_core::r2s_core_framing
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
    std_msgs::std_msgs__rosidl_typesupport_cpp
    tf2_msgs::tf2_msgs__rosidl_typesupport_cpp)
  target_compile_options(bridge_seed_probe PRIVATE ${R2S_BRIDGE_WARNINGS})

  add_executable(fuzz_bridge_converter fuzz/fuzz_bridge_converter.cpp)
  target_link_libraries(fuzz_bridge_converter
    r2s_bridge_component
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
    std_msgs::std_msgs__rosidl_typesupport_cpp
    tf2_msgs::tf2_msgs__rosidl_typesupport_cpp)
  target_compile_options(fuzz_bridge_converter PRIVATE ${R2S_BRIDGE_WARNINGS})
  target_link_options(fuzz_bridge_converter PRIVATE -fsanitize=fuzzer,address,undefined)
endif()

# The launch file and the example parameters install into the package share,
# so the launch test and the e2e framework find them without the sources.
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The ament linters stay advisory: the ament-lint CI job reports their
  # findings and never fails this build, until the cleanup tickets land.
  option(R2S_AMENT_LINT "Run the ament linters (advisory, see #508)" OFF)
  if(R2S_AMENT_LINT)
    # The bridge lints with the tree's uncrustify config, not the stock one,
    # so both formatters enforce the same style (#720). The hook takes the
    # file through its extra arguments, which it forwards to ament_uncrustify.
    set(ament_cmake_uncrustify_ADDITIONAL_ARGS "CONFIG_FILE;${CMAKE_CURRENT_SOURCE_DIR}/ament_code_style.cfg")
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
  endif()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(class_loader REQUIRED)
  find_package(yaml-cpp REQUIRED)

  # The conformance vectors live at the repository root; an isolated package
  # build (bloom) has no checkout, so the vector-driven tests below build only
  # where the vectors exist. CI always builds from a checkout and runs them.
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../spec/vectors/frames")
    set(R2S_VECTORS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../spec/vectors")
  else()
    message(STATUS "r2s_bridge: no checkout vectors; skipping the vector-driven tests")
  endif()

  # The fakes are shared by every bridge test, so they build once instead of
  # being copied into each test file.
  add_library(r2s_bridge_test_support STATIC
    test/support/fake_transport.cpp
    test/support/manual_clock.cpp)
  target_include_directories(r2s_bridge_test_support PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/support>)
  target_link_libraries(r2s_bridge_test_support PUBLIC r2s_bridge_component)
  target_compile_options(r2s_bridge_test_support PRIVATE ${R2S_BRIDGE_WARNINGS})

  ament_add_gtest(test_parameters test/test_parameters.cpp)
  target_link_libraries(test_parameters r2s_bridge_component r2s_bridge_test_support)

  ament_add_gtest(test_component_load test/test_component_load.cpp)
  target_compile_definitions(test_component_load PRIVATE
    R2S_BRIDGE_COMPONENT_LIBRARY="$<TARGET_FILE:r2s_bridge_component>")
  target_link_libraries(test_component_load
    class_loader::class_loader
    diagnostic_msgs::diagnostic_msgs__rosidl_typesupport_cpp
    rclcpp_components::component
    rclcpp::rclcpp
    r2s_bridge_test_support)

  ament_add_gtest(test_fake_transport test/test_fake_transport.cpp)
  target_link_libraries(test_fake_transport r2s_bridge_test_support)

  ament_add_gtest(test_manual_clock test/test_manual_clock.cpp)
  target_link_libraries(test_manual_clock r2s_bridge_test_support)

  # The sanitiser and the drop throttle are plain C++ with no clock or ROS
  # context, so their tests need neither.
  ament_add_gtest(test_sanitize test/test_sanitize.cpp)
  target_link_libraries(test_sanitize r2s_bridge_test_support)

  # The scheduler is plain C++ over a nanosecond clock, so its tests need no
  # ROS context.
  ament_add_gtest(test_scheduler test/test_scheduler.cpp)
  target_link_libraries(test_scheduler r2s_bridge_test_support)
  # The time-sync estimator is plain C++ over nanosecond counts, so its tests
  # need no ROS context.
  ament_add_gtest(test_time_sync test/test_time_sync.cpp)
  target_link_libraries(test_time_sync r2s_bridge_test_support)

  # The handshake walk is header-private plain C++ with no clock or link, so
  # its test includes the bridge sources directly and needs no ROS context.
  ament_add_gtest(test_handshake_walk test/test_handshake_walk.cpp)
  target_include_directories(test_handshake_walk PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_compile_options(test_handshake_walk PRIVATE ${R2S_BRIDGE_WARNINGS})

  # The reliable stream is header-private plain C++ with no clock or link,
  # like the handshake walk, so its test includes the bridge sources directly
  # and needs no ROS context.
  ament_add_gtest(test_reliable_stream test/test_reliable_stream.cpp)
  target_include_directories(test_reliable_stream PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_compile_options(test_reliable_stream PRIVATE ${R2S_BRIDGE_WARNINGS})

  ament_add_gtest(test_session_without_executor test/test_session_without_executor.cpp)
  target_link_libraries(test_session_without_executor r2s_bridge_test_support)

  # The framing test feeds each frame vector byte by byte through the linked
  # core framer and compares the frame.
  if(DEFINED R2S_VECTORS_DIR)
    ament_add_gtest(test_framing test/test_framing.cpp)
    target_compile_definitions(test_framing PRIVATE
      R2S_FRAMES_VECTOR_DIR="${R2S_VECTORS_DIR}/frames")
    target_link_libraries(test_framing
      r2s_bridge_test_support r2s_core::r2s_core_framing yaml-cpp::yaml-cpp)

    # The session reads the transcript vectors and drives the fake link and
    # the manual clock.
    ament_add_gtest(test_session test/test_session.cpp)
    target_compile_definitions(test_session PRIVATE
      R2S_SESSION_VECTOR_DIR="${R2S_VECTORS_DIR}/session"
      R2S_FRAMES_VECTOR_DIR="${R2S_VECTORS_DIR}/frames")
    target_link_libraries(test_session
      r2s_bridge_test_support r2s_core::r2s_core_framing yaml-cpp::yaml-cpp)

    # The wire reader test decodes the spec varint vectors through the
    # shared reader.
    ament_add_gtest(test_wire_reader test/test_wire_reader.cpp)
    target_compile_definitions(test_wire_reader PRIVATE
      R2S_VARINT_VECTOR_DIR="${R2S_VECTORS_DIR}/varint")
    target_link_libraries(test_wire_reader
      r2s_bridge_component r2s_core::r2s_core_framing yaml-cpp::yaml-cpp)
  endif()

  # The type support test loads the installed message packages for real, so
  # it needs them at test time (std_msgs) as well as at build time.
  ament_add_gtest(test_type_support test/test_type_support.cpp)
  target_link_libraries(test_type_support r2s_bridge_test_support)

  # The converter test loads the installed message packages for real and
  # compares every message vector with rclcpp serialization, so it needs the
  # message C++ headers at build time and the packages at test time.
  find_package(geometry_msgs REQUIRED)
  find_package(rcl_interfaces REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(tf2_msgs REQUIRED)
  if(DEFINED R2S_VECTORS_DIR)
    ament_add_gtest(test_converter test/test_converter.cpp)
    target_compile_definitions(test_converter PRIVATE
      R2S_MESSAGES_VECTOR_DIR="${R2S_VECTORS_DIR}/messages")
    target_link_libraries(test_converter
      r2s_bridge_component
      yaml-cpp::yaml-cpp
      geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
      rcl_interfaces::rcl_interfaces__rosidl_typesupport_cpp
      sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
      std_msgs::std_msgs__rosidl_typesupport_cpp
      tf2_msgs::tf2_msgs__rosidl_typesupport_cpp)
  endif()

  # The service introspection test loads the service packages for real, so it
  # needs std_srvs (found above) at build and test time.
  ament_add_gtest(test_service_types test/test_service_types.cpp)
  target_link_libraries(test_service_types
    r2s_bridge_component
    std_srvs::std_srvs__rosidl_typesupport_cpp)

  # The action introspection test loads the action packages for real, so it
  # needs tf2_msgs and action_msgs targets (found at top level).
  ament_add_gtest(test_action_types test/test_action_types.cpp)
  target_link_libraries(test_action_types
    r2s_bridge_component
    action_msgs::action_msgs__rosidl_typesupport_cpp
    tf2_msgs::tf2_msgs__rosidl_typesupport_cpp)

  # openpty comes from libutil; the pty test uses it instead of a device.
  # The read-buffering test frames through the core framer, so it links the
  # fakes for the clock and the core framing library for the codec.
  ament_add_gtest(test_termios_transport test/test_termios_transport.cpp)
  target_link_libraries(test_termios_transport
    r2s_bridge_component r2s_bridge_test_support r2s_core::r2s_core_framing util)

  # The waitable drives one wait set by hand against a pty, so a wakeup is
  # what it asserts, not a poll loop's output; openpty comes from libutil.
  ament_add_gtest(test_link_waitable test/test_link_waitable.cpp)
  target_link_libraries(test_link_waitable r2s_bridge_component
    r2s_bridge_test_support std_msgs::std_msgs__rosidl_typesupport_cpp util)

  # The server waker watches raw rcl servers by hand, so a wakeup is what
  # it asserts, not a take a poll loop could have produced.
  ament_add_gtest(test_server_waker test/test_server_waker.cpp)
  target_include_directories(test_server_waker PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test/support)
  target_link_libraries(test_server_waker
    r2s_bridge_component
    action_msgs::action_msgs__rosidl_typesupport_cpp
    rclcpp_action::rclcpp_action
    std_srvs::std_srvs__rosidl_typesupport_cpp
    tf2_msgs::tf2_msgs__rosidl_typesupport_cpp)

  # The core port seam is header-private to the bridge sources, so its test
  # includes them directly. It attaches scripted transports, so it links the
  # test fakes and sees the same link count as the component.
  ament_add_gtest(test_core_port test/test_core_port.cpp)
  target_include_directories(test_core_port PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src)
  target_link_libraries(test_core_port
    r2s_bridge_component r2s_bridge_test_support r2s_core::r2s_core_framing)

  # The ROS clock is plain C++ over a callback, so its tests need no node.
  ament_add_gtest(test_ros_clock test/test_ros_clock.cpp)
  target_link_libraries(test_ros_clock r2s_bridge_component)

  # The router drives a real node with a scripted link and real type support,
  # covering remapping, QoS and both traffic directions end to end. The raw
  # rcl clients craft hostile ids, so the test also links the C type support.
  find_package(rclcpp_action REQUIRED)
  ament_add_gtest(test_router test/test_router.cpp)
  target_link_libraries(test_router
    r2s_bridge_component
    r2s_bridge_test_support
    r2s_core::r2s_core_framing
    action_msgs::action_msgs__rosidl_typesupport_c
    action_msgs::action_msgs__rosidl_typesupport_cpp
    geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
    rclcpp_action::rclcpp_action
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
    std_msgs::std_msgs__rosidl_typesupport_cpp
    std_srvs::std_srvs__rosidl_typesupport_c
    std_srvs::std_srvs__rosidl_typesupport_cpp
    tf2_msgs::tf2_msgs__rosidl_typesupport_c
    tf2_msgs::tf2_msgs__rosidl_typesupport_cpp)

  # The topic family behind the router: the topic router tests live here,
  # proving the same routes the router test proves for the other families.
  ament_add_gtest(test_router_topics test/test_router_topics.cpp)
  target_link_libraries(test_router_topics
    r2s_bridge_component
    r2s_bridge_test_support
    r2s_core::r2s_core_framing
    action_msgs::action_msgs__rosidl_typesupport_c
    action_msgs::action_msgs__rosidl_typesupport_cpp
    geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
    rclcpp_action::rclcpp_action
    sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
    std_msgs::std_msgs__rosidl_typesupport_cpp
    std_srvs::std_srvs__rosidl_typesupport_c
    std_srvs::std_srvs__rosidl_typesupport_cpp
    tf2_msgs::tf2_msgs__rosidl_typesupport_c
    tf2_msgs::tf2_msgs__rosidl_typesupport_cpp)

  # One hostile device per test, each asserting a documented resource
  # bound under attack. The "hostile" label names the suite; isolation
  # comes from the leased DDS domain per suite run in bridge-test.sh,
  # so one run never sees another run's graph.
  ament_add_gtest(test_hostile_device test/test_hostile_device.cpp)
  target_link_libraries(test_hostile_device
    r2s_bridge_component
    r2s_bridge_test_support
    r2s_core::r2s_core_framing
    geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
    std_msgs::std_msgs__rosidl_typesupport_cpp)
  set_tests_properties(test_hostile_device PROPERTIES LABELS "hostile")

  # A publish that fails on the ROS graph (a context shutting down under
  # the poll loop) is logged, counted and survived, never an abort.
  ament_add_gtest(test_router_publish_failure test/test_router_publish_failure.cpp)
  target_link_libraries(test_router_publish_failure
    r2s_bridge_component
    r2s_bridge_test_support
    r2s_core::r2s_core_framing
    std_msgs::std_msgs__rosidl_typesupport_cpp)

  # The diagnostics snapshot reports the same scripted link through the
  # router's public interface, covering the H8 values after losses and errors.
  ament_add_gtest(test_diagnostics test/test_diagnostics.cpp)
  target_link_libraries(test_diagnostics
    r2s_bridge_component
    r2s_bridge_test_support
    r2s_core::r2s_core_framing
    geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
    std_msgs::std_msgs__rosidl_typesupport_cpp)

  # The /diagnostics payload rendering, through the real builder and no node.
  ament_add_gtest(test_diagnostics_msg test/test_diagnostics_msg.cpp)
  target_link_libraries(test_diagnostics_msg
    r2s_bridge_component
    diagnostic_msgs::diagnostic_msgs__rosidl_typesupport_cpp)

  # The bridge publishes /diagnostics from its poll timer, proven against a
  # pty instead of hardware.
  ament_add_gtest(test_bridge_diagnostics test/test_bridge_diagnostics.cpp)
  target_include_directories(test_bridge_diagnostics PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test/support)
  target_link_libraries(test_bridge_diagnostics
    r2s_bridge_component
    r2s_bridge_test_support
    r2s_core::r2s_core_framing
    diagnostic_msgs::diagnostic_msgs__rosidl_typesupport_cpp)

  # The bridge under a multi-threaded executor, proven against a pty: one
  # shared callback group and intact traffic both ways.
  ament_add_gtest(test_bridge_threading test/test_bridge_threading.cpp)
  target_include_directories(test_bridge_threading PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test/support)
  target_link_libraries(test_bridge_threading
    r2s_bridge_component
    r2s_bridge_test_support
    r2s_core::r2s_core_framing
    geometry_msgs::geometry_msgs__rosidl_typesupport_cpp
    std_msgs::std_msgs__rosidl_typesupport_cpp
    util)
endif()

ament_export_targets(export_r2s_bridge HAS_LIBRARY_TARGET)
# Every package the exported target names, or a consumer's configure fails.
# r2s_core is one of them although it links privately: CMake keeps a static
# library in a shared library's link interface.
ament_export_dependencies(
  action_msgs
  diagnostic_msgs
  r2s_core
  rcl_action
  rclcpp
  rclcpp_components
  rcpputils
  rmw
  rosidl_runtime_cpp
  rosidl_typesupport_introspection_cpp)
ament_package()
