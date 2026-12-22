# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Unit tests (test_*.c, one executable each), must-fail tests (must_fail/*.c,
# which pass only by failing with the expected message) and vector tests (one
# executable per vector kind and check). Runners come from tools/unity_runner.py.

# An isolated package build (bloom) has no checkout siblings: without the
# runner tool and the conformance vectors there is nothing to run, so the
# tests stay out and the package still configures. CI always builds from a
# checkout and runs them all.
if(NOT EXISTS "${R2S_REPO_ROOT}/tools/unity_runner.py" OR
   NOT EXISTS "${R2S_REPO_ROOT}/spec/vectors/frames")
  message(STATUS "core: no checkout siblings; skipping the host tests")
  return()
endif()

# Unity keeps its own style, so it builds without the core's warning flags.
add_library(unity STATIC vendor/unity/unity.c)
target_include_directories(unity SYSTEM PUBLIC vendor/unity)

# The ring is compiled only with R2S_WITH_RX_RING, so its tests build rx.c
# again with the switch on instead of changing the configuration every other
# test shares. One build per ring size: the header's default, and the smallest
# the header allows, which the default-size tests cannot reach.
function(r2s_ring_library target)
  add_library(${target} STATIC "${CMAKE_CURRENT_SOURCE_DIR}/../src/rx.c")
  target_include_directories(${target} PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../include")
  target_compile_definitions(${target} PUBLIC R2S_WITH_RX_RING)
  target_compile_options(${target} PRIVATE ${R2S_WARNINGS})
  if(ARGC GREATER 1)
    target_compile_definitions(${target} PUBLIC R2S_RX_RING_SIZE=${ARGV1})
  endif()
endfunction()

r2s_ring_library(r2s_rx_ring)
r2s_ring_library(r2s_rx_ring_min 2)

function(r2s_support_lib name core_lib)
  add_library(${name} STATIC support/bytes.c support/fake_port.c support/fake_port_unity.c
                             support/frames.c support/handwritten.c support/rcobs.c)
  target_include_directories(${name} PUBLIC support)
  target_compile_options(${name} PRIVATE ${R2S_WARNINGS})
  target_link_libraries(${name} PUBLIC unity ${core_lib})
  # Unity calls setUp and tearDown, so they are linked as an object, not from an archive.
  target_sources(${name} INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/support/hooks.c")
  # The default dispatch is linked the same way, as an object in every test
  # binary: an archive member would not be extracted for a symbol the core only
  # names later. The link tests override it with their strong definition.
  target_sources(${name} INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/support/dispatch_default.c")
endfunction()

r2s_support_lib(r2s_test_support r2s_core)

# The transcript firmware announces a 1 MHz tick without logging or time sync,
# while the host test build runs at 1 kHz with both. The replay compiles the
# core again with the transcript's values, so its HELLO matches byte for
# byte. Each -U drops the directory-wide define after its -D, which CMake
# emits first; both spellings are POSIX compiler options.
file(GLOB_RECURSE R2S_SESSION_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../src/*.c")
add_library(r2s_core_session STATIC ${R2S_SESSION_SOURCES})
target_include_directories(r2s_core_session PUBLIC ../include)
target_compile_options(r2s_core_session PRIVATE ${R2S_WARNINGS})
target_compile_definitions(r2s_core_session PRIVATE R2S_TICK_HZ=1000000)
# The session transcripts predate parameters and the reliable channel, and
# frozen vectors never change for a new feature: the replay build leaves
# those bits out, the way it leaves logging and time out. The parameter
# walk, the reliable exchange and the actions channel are covered by unit
# tests and the bridge replay instead.
target_compile_options(r2s_core_session PRIVATE -UR2S_WITH_LOG -UR2S_WITH_TIME -UR2S_WITH_PARAMS
                                                     -UR2S_WITH_SERVICES -UR2S_WITH_ACTIONS)
r2s_support_lib(r2s_session_support r2s_core_session)

# The exchange build behind the host-giveup session vectors: parameters,
# services and actions with the transcript's tick, without logging or time,
# so the exchange runs the real MCU receivers. Each -U drops the
# directory-wide define after its -D, which CMake emits first.
file(GLOB_RECURSE R2S_SESSION_FULL_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../src/*.c")
add_library(r2s_core_session_full STATIC ${R2S_SESSION_FULL_SOURCES})
target_include_directories(r2s_core_session_full PUBLIC ../include)
target_compile_options(r2s_core_session_full PRIVATE ${R2S_WARNINGS})
target_compile_definitions(r2s_core_session_full PRIVATE R2S_TICK_HZ=1000000)
target_compile_options(r2s_core_session_full PRIVATE -UR2S_WITH_LOG -UR2S_WITH_TIME)
r2s_support_lib(r2s_session_full_support r2s_core_session_full)

# The services-only build behind the service example sketch: services without
# parameters, actions, logging or time, so the HELLO feature test pins the
# services bit riding with the reliable one. Each -U drops the
# directory-wide define after its -D, which CMake emits first.
file(GLOB_RECURSE R2S_SVC_ONLY_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../src/*.c")
add_library(r2s_core_services_only STATIC ${R2S_SVC_ONLY_SOURCES})
target_include_directories(r2s_core_services_only PUBLIC ../include)
target_compile_options(r2s_core_services_only PRIVATE ${R2S_WARNINGS})
target_compile_options(r2s_core_services_only PRIVATE -UR2S_WITH_LOG -UR2S_WITH_TIME -UR2S_WITH_PARAMS
                                                     -UR2S_WITH_ACTIONS)
r2s_support_lib(r2s_services_only_support r2s_core_services_only)

# The message vectors nest four deep (a Time in a Header in a TransformStamped
# in TFMessage), past the R2S_MAX_NEST=2 every other test builds with, so
# their runner links a core with room for two more levels. The target
# definition comes after the directory's, so it wins.
file(GLOB_RECURSE R2S_NEST4_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../src/*.c")
add_library(r2s_core_nest4 STATIC ${R2S_NEST4_SOURCES})
target_include_directories(r2s_core_nest4 PUBLIC ../include)
target_compile_options(r2s_core_nest4 PRIVATE ${R2S_WARNINGS})
# The -U drops the directory's R2S_MAX_NEST=2 after its -D, and the -D after
# it sets the deeper stack; a second -D would warn as a redefinition.
target_compile_options(r2s_core_nest4 PRIVATE -UR2S_MAX_NEST -DR2S_MAX_NEST=4)
r2s_support_lib(r2s_test_support_nest4 r2s_core_nest4)

# The handwritten publish wrappers and dispatch, with the handler their tests
# provide: only the link tests need them, so they stay out of the shared
# support library.
add_library(r2s_handwritten_firmware STATIC support/handwritten_firmware.c)
target_include_directories(r2s_handwritten_firmware PUBLIC support)
target_compile_options(r2s_handwritten_firmware PRIVATE ${R2S_WARNINGS})
target_link_libraries(r2s_handwritten_firmware PUBLIC r2s_core)

# Test functions are found by the generated runner, not declared in headers.
set(R2S_TEST_WARNINGS ${R2S_WARNINGS})
list(REMOVE_ITEM R2S_TEST_WARNINGS -Wmissing-prototypes)

set(R2S_RUNNER_TOOL "${R2S_REPO_ROOT}/tools/unity_runner.py")

# A test built under an explicit name, so one source runs against several
# core builds: the services-only and the plain-session libraries run the
# reliable-channel unit tests, not only the handshake checks. Remaining
# arguments name what the test links.
function(r2s_unit_test_as name source)
  set(runner "${CMAKE_CURRENT_BINARY_DIR}/${name}_runner.c")
  add_custom_command(
    OUTPUT "${runner}"
    COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" tests "${CMAKE_CURRENT_SOURCE_DIR}/${source}" "${runner}"
    DEPENDS "${source}" "${R2S_RUNNER_TOOL}"
    VERBATIM)
  add_executable(${name} "${source}" "${runner}")
  target_compile_options(${name} PRIVATE ${R2S_TEST_WARNINGS})
  # A test whose build is its own names what it links instead of the shared
  # fake port, which cannot provide a symbol the core defines.
  if(ARGC GREATER 2)
    target_link_libraries(${name} PRIVATE ${ARGN})
  else()
    target_link_libraries(${name} PRIVATE r2s_test_support)
  endif()
  # One ctest entry per test function, read at configure time; editing the
  # source re-runs the configure step.
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/${source}")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${R2S_RUNNER_TOOL}" names "${CMAKE_CURRENT_SOURCE_DIR}/${source}"
    OUTPUT_VARIABLE test_functions OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
  string(REPLACE "\n" ";" test_functions "${test_functions}")
  foreach(fn ${test_functions})
    add_test(NAME ${name}.${fn} COMMAND ${name} ${fn})
  endforeach()
endfunction()

function(r2s_unit_test source)
  get_filename_component(name "${source}" NAME_WE)
  r2s_unit_test_as(${name} "${source}" ${ARGN})
endfunction()

# r2s_vector_test(<name> <kind> <check.c> <yaml>...): runs every case of the
# files through the kind's check function in <check.c>. Paths are passed
# relative to the repository, so failure messages name the vector file.
function(r2s_vector_test name kind check)
  set(files)
  foreach(f ${ARGN})
    file(RELATIVE_PATH rel "${R2S_REPO_ROOT}" "${f}")
    list(APPEND files "${rel}")
  endforeach()
  if(NOT files)
    return()
  endif()
  set(runner "${CMAKE_CURRENT_BINARY_DIR}/${name}_runner.c")
  add_custom_command(
    OUTPUT "${runner}"
    COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" vectors ${kind} "${CMAKE_CURRENT_SOURCE_DIR}/${check}"
            "${runner}" ${files}
    WORKING_DIRECTORY "${R2S_REPO_ROOT}"
    DEPENDS ${ARGN} "${R2S_RUNNER_TOOL}"
    VERBATIM)
  add_executable(${name} "${check}" "${runner}")
  target_compile_options(${name} PRIVATE ${R2S_TEST_WARNINGS})
  target_link_libraries(${name} PRIVATE r2s_test_support)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

file(GLOB unit_tests CONFIGURE_DEPENDS RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}" test_*.c)
# The ring tests have their own builds (r2s_rx_ring, r2s_rx_ring_min), so they
# are registered below with those libraries instead of the shared support.
# The dispatch test also links the handwritten firmware wiring, which carries
# the handler the test provides.
list(REMOVE_ITEM unit_tests test_rx_ring.c test_rx_ring_min.c test_codec_dispatch.c test_error.c)
# The services-only HELLO test links its own build (r2s_core_services_only),
# so it leaves the glob with the ring tests and registers below with that
# support library instead of the shared one.
list(REMOVE_ITEM unit_tests test_session_features.c)
foreach(source ${unit_tests})
  r2s_unit_test(${source})
endforeach()
r2s_unit_test(test_codec_dispatch.c unity r2s_test_support r2s_handwritten_firmware)
r2s_unit_test(test_error.c unity r2s_test_support r2s_handwritten_firmware)
r2s_unit_test(test_session_features.c unity r2s_services_only_support)
# The services-only build runs the services re-handshake reset, and the
# plain-session build runs the link reset: the reduced libraries prove the
# handshake reset, not only the HELLO exchange. Each test target compiles
# with its library's own feature switches, so the test sources observe the
# same build they link.
r2s_unit_test_as(test_services_rehandshake_svc_only test_services_rehandshake.c unity
  r2s_services_only_support)
target_compile_options(test_services_rehandshake_svc_only PRIVATE -UR2S_WITH_LOG -UR2S_WITH_TIME
  -UR2S_WITH_PARAMS -UR2S_WITH_ACTIONS)
r2s_unit_test_as(test_rehandshake_svc_only test_rehandshake.c unity r2s_services_only_support)
target_compile_options(test_rehandshake_svc_only PRIVATE -UR2S_WITH_LOG -UR2S_WITH_TIME
  -UR2S_WITH_PARAMS -UR2S_WITH_ACTIONS)
r2s_unit_test_as(test_rehandshake_session test_rehandshake.c unity r2s_session_support)
target_compile_options(test_rehandshake_session PRIVATE -UR2S_WITH_LOG -UR2S_WITH_TIME
  -UR2S_WITH_PARAMS -UR2S_WITH_SERVICES -UR2S_WITH_ACTIONS)
target_compile_definitions(test_rehandshake_session PRIVATE R2S_TICK_HZ=1000000)

add_executable(cxx_headers cxx_headers.cpp)
target_link_libraries(cxx_headers PRIVATE r2s_test_support)
target_compile_options(cxx_headers PRIVATE -Wall -Wextra -Werror)
add_test(NAME cxx_headers COMMAND cxx_headers)

# A const parameter table must not configure: the session writes the live
# values, so a flash-placed table would fault on Cortex-M. The probe passes
# a const table the old signature invited; the check passes only when the
# probe fails to compile naming the qualifier, in every build the suite
# runs. The check runs on the host interpreter, which a cross emulator
# cannot execute, so a build that sets one leaves this test out: the
# big-endian suite runs the same check directly with the cross compiler.
if(NOT CMAKE_CROSSCOMPILING_EMULATOR)
  add_test(NAME params_const_rejected
    COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/params_const_check.py"
      "${CMAKE_C_COMPILER}" "${CMAKE_CURRENT_SOURCE_DIR}/params_const_probe.c"
      "${CMAKE_CURRENT_SOURCE_DIR}/../include")
endif()

# A frame past the CRC-16 detection envelope warns but still builds, and a
# frame at the edge stays silent. The check runs on the host interpreter,
# which a cross emulator cannot execute, so a build that sets one leaves
# this test out with the const-table probe: the big-endian suite runs the
# same check directly with the cross compiler.
if(NOT CMAKE_CROSSCOMPILING_EMULATOR)
  add_test(NAME max_frame_warning
    COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/max_frame_warning_check.py"
      "${CMAKE_C_COMPILER}" "${CMAKE_CURRENT_SOURCE_DIR}/max_frame_warning_probe.c"
      "${CMAKE_CURRENT_SOURCE_DIR}/../include")
endif()

# Power-up probe: its own main without the Unity reset, so it observes the
# BSS defaults the firmware boots with.
add_executable(powerup_hello powerup_hello.c)
target_compile_options(powerup_hello PRIVATE ${R2S_TEST_WARNINGS})
target_link_libraries(powerup_hello PRIVATE r2s_test_support)
add_test(NAME powerup_hello COMMAND powerup_hello)

r2s_unit_test(test_rx_ring.c unity r2s_rx_ring)
r2s_unit_test(test_rx_ring_min.c unity r2s_rx_ring_min)

# Proof that a failing assertion fails: without these, a check that silently
# returned early would make every test pass.
r2s_unit_test(must_fail/bytes_mismatch.c)
set_tests_properties(bytes_mismatch.test_must_fail_assert_bytes_reports_a_mismatch PROPERTIES
  PASS_REGULAR_EXPRESSION "bytes_mismatch\\.c:[0-9]+:test_must_fail_assert_bytes_reports_a_mismatch:FAIL: demo: expected \\[01 02\\] \\(2 bytes\\), got \\[01 03 04\\] \\(3 bytes\\)")
r2s_unit_test(must_fail/overrun_unnoticed.c)
set_tests_properties(overrun_unnoticed.test_must_fail_an_unnoticed_overrun_fails_the_test PROPERTIES PASS_REGULAR_EXPRESSION "core wrote past tx_free")
r2s_unit_test(must_fail/selftest_mismatch.c)
target_sources(selftest_mismatch PRIVATE support/vector_selftest.c)
set_tests_properties(selftest_mismatch.test_must_fail_selftest_rejects_mistranscribed_bytes PROPERTIES
  PASS_REGULAR_EXPRESSION "must_fail case 0 \\[COB-1\\] decoded: expected \\[11 22\\]")

# The self-test runs the fixtures and every published vector of each kind
# through support/vector_selftest.c, so the transcription is checked before
# the modules (C2 to C4) register their own checks for the same files.
set(R2S_VECTOR_KINDS crc frames messages rcobs session time varint)
foreach(kind ${R2S_VECTOR_KINDS})
  file(GLOB fixtures CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/vectors/${kind}/*.yaml")
  file(GLOB published CONFIGURE_DEPENDS "${R2S_REPO_ROOT}/spec/vectors/${kind}/*.yaml")
  r2s_vector_test(vectors_selftest_fixtures_${kind} ${kind} support/vector_selftest.c ${fixtures})
  r2s_vector_test(vectors_selftest_${kind} ${kind} support/vector_selftest.c ${published})
endforeach()

# Conformance: the published vectors through each module that implements a kind.
file(GLOB crc_vectors CONFIGURE_DEPENDS "${R2S_REPO_ROOT}/spec/vectors/crc/*.yaml")
r2s_vector_test(vectors_crc crc vectors/crc_check.c ${crc_vectors})

file(GLOB varint_vectors CONFIGURE_DEPENDS "${R2S_REPO_ROOT}/spec/vectors/varint/*.yaml")
r2s_vector_test(vectors_varint varint vectors/varint_check.c ${varint_vectors})

file(GLOB rcobs_vectors CONFIGURE_DEPENDS "${R2S_REPO_ROOT}/spec/vectors/rcobs/*.yaml")
r2s_vector_test(vectors_rcobs rcobs vectors/rcobs_check.c ${rcobs_vectors})

file(GLOB frames_vectors CONFIGURE_DEPENDS "${R2S_REPO_ROOT}/spec/vectors/frames/*.yaml")
r2s_vector_test(vectors_frames frames vectors/frames_check.c ${frames_vectors})

# The messages runner builds its descriptor tables from r2s-gen: the structs
# and tables are emitted into the runner itself, so every target decodes
# with its own sizes, offsets and byte order, and custom types need no
# hand-written struct images.
file(GLOB messages_vectors CONFIGURE_DEPENDS "${R2S_REPO_ROOT}/spec/vectors/messages/*.yaml")
set(messages_runner "${CMAKE_CURRENT_BINARY_DIR}/vectors_messages_runner.c")
add_custom_command(
  OUTPUT "${messages_runner}"
  COMMAND "${Python3_EXECUTABLE}"
          "${R2S_RUNNER_TOOL}" vectors messages "${CMAKE_CURRENT_SOURCE_DIR}/vectors/messages_check.c"
          "${messages_runner}" ${messages_vectors}
  WORKING_DIRECTORY "${R2S_REPO_ROOT}"
  DEPENDS ${messages_vectors} "${R2S_RUNNER_TOOL}"
  VERBATIM)
add_executable(vectors_messages vectors/messages_check.c "${messages_runner}")
target_compile_options(vectors_messages PRIVATE ${R2S_TEST_WARNINGS})
target_link_libraries(vectors_messages PRIVATE r2s_test_support_nest4)
add_test(NAME vectors_messages COMMAND vectors_messages)

file(GLOB time_vectors CONFIGURE_DEPENDS "${R2S_REPO_ROOT}/spec/vectors/time/*.yaml")
r2s_vector_test(vectors_time time vectors/time_check.c ${time_vectors})
# The replay runs the transcripts the conforming session passes byte for
# The replay runs the transcripts the conforming session passes byte for
# byte. Loss and reset need harness reenactment: a lost frame is not fed, an
# expired link is fired early, a reboot reconfigures with the announced table.
# The reenactment lives in vectors/session_check.c, next to each transcript.
# The replay links the session build above, whose tick the transcripts pin, so
# it cannot use the shared support library and registers by hand.
set(R2S_SESSION_REPLAY_NAMES boot_handshake boot_wait_expiry duplicate_id_mixed_directions duplicate_name_both_directions empty_topics
                             link_timeout pub_sub_handshake reset_same_token reset_zero_token topic_retry
                             topic_retry_exhausted)
set(R2S_SESSION_REPLAY_PATHS)
foreach(name ${R2S_SESSION_REPLAY_NAMES})
  set(path "${R2S_REPO_ROOT}/spec/vectors/session/${name}.yaml")
  file(RELATIVE_PATH rel "${R2S_REPO_ROOT}" "${path}")
  list(APPEND R2S_SESSION_REPLAY_FILES "${rel}")
  list(APPEND R2S_SESSION_REPLAY_PATHS "${path}")
endforeach()
set(session_runner "${CMAKE_CURRENT_BINARY_DIR}/vectors_session_runner.c")
add_custom_command(
  OUTPUT "${session_runner}"
  COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" vectors session
          "${CMAKE_CURRENT_SOURCE_DIR}/vectors/session_check.c" "${session_runner}"
          ${R2S_SESSION_REPLAY_FILES}
  WORKING_DIRECTORY "${R2S_REPO_ROOT}"
  DEPENDS ${R2S_SESSION_REPLAY_PATHS} "${R2S_RUNNER_TOOL}"
  VERBATIM)
add_executable(vectors_session vectors/session_check.c "${session_runner}")
target_compile_options(vectors_session PRIVATE ${R2S_TEST_WARNINGS})
target_compile_definitions(vectors_session PRIVATE R2S_TICK_HZ=1000000)
target_link_libraries(vectors_session PRIVATE r2s_session_support)
add_test(NAME vectors_session COMMAND vectors_session)

# The parameter, service and action transcripts replay MCU-side through a
# second build with every feature on: the DECLARE steps configure the
# firmware, and the handshake HELLO is field-checked against the feature
# set the vector names instead of byte-matched, since one build replays
# every transcript while sizes and bits moved on since the vectors froze.
# The exchange-only transcripts carry no handshake, so the harness in
# vectors/session_full_check.c synthesizes one to CONNECTED with the
# pre-history their counters assume, and drives the application side the
# transcripts need. It links the shared all-features support library, so
# it registers by hand like the session replay above.
set(R2S_SESSION_FULL_NAMES
  param_walk
  param_walk_bounded
  param_walk_retry
  param_set_reliable
  param_set_giveup
  param_set_after_giveup
  param_rehandshake
  service_walk
  service_walk_bounded
  service_call
  service_after_giveup
  service_request_busy
  service_response_busy
  service_not_connected
  action_walk
  action_walk_bounded
  action_goal
  action_after_giveup
  action_cancel
  action_second_goal
  action_reset_abort)
set(R2S_SESSION_FULL_PATHS)
set(R2S_SESSION_FULL_FILES)
foreach(name ${R2S_SESSION_FULL_NAMES})
  set(path "${R2S_REPO_ROOT}/spec/vectors/session/${name}.yaml")
  file(RELATIVE_PATH rel "${R2S_REPO_ROOT}" "${path}")
  list(APPEND R2S_SESSION_FULL_FILES "${rel}")
  list(APPEND R2S_SESSION_FULL_PATHS "${path}")
endforeach()
set(session_full_runner "${CMAKE_CURRENT_BINARY_DIR}/vectors_session_full_runner.c")
add_custom_command(
  OUTPUT "${session_full_runner}"
  COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" vectors session
          "${CMAKE_CURRENT_SOURCE_DIR}/vectors/session_full_check.c" "${session_full_runner}"
          ${R2S_SESSION_FULL_FILES}
  WORKING_DIRECTORY "${R2S_REPO_ROOT}"
  DEPENDS ${R2S_SESSION_FULL_PATHS} "${R2S_RUNNER_TOOL}"
  VERBATIM)
add_executable(vectors_session_full vectors/session_full_check.c "${session_full_runner}")
target_compile_options(vectors_session_full PRIVATE ${R2S_TEST_WARNINGS})
target_compile_definitions(vectors_session_full PRIVATE R2S_TICK_HZ=1000)
target_link_libraries(vectors_session_full PRIVATE r2s_test_support)
add_test(NAME vectors_session_full COMMAND vectors_session_full)

# The time transcript replays against a time-only 1 MHz build: its sizes
# and feature bit match that build, so the HELLO matches byte for byte.
file(GLOB_RECURSE R2S_TIMEONLY_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../src/*.c")
add_library(r2s_core_timeonly STATIC ${R2S_TIMEONLY_SOURCES})
target_include_directories(r2s_core_timeonly PUBLIC ../include)
target_compile_options(r2s_core_timeonly PRIVATE ${R2S_WARNINGS})
target_compile_definitions(r2s_core_timeonly PRIVATE R2S_TICK_HZ=1000000)
target_compile_options(r2s_core_timeonly PRIVATE -UR2S_WITH_LOG -UR2S_WITH_PARAMS -UR2S_WITH_SERVICES
                                                 -UR2S_WITH_ACTIONS)
r2s_support_lib(r2s_timeonly_support r2s_core_timeonly)
set(session_time_runner "${CMAKE_CURRENT_BINARY_DIR}/vectors_session_time_runner.c")
add_custom_command(
  OUTPUT "${session_time_runner}"
  COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" vectors session
          "${CMAKE_CURRENT_SOURCE_DIR}/vectors/session_time_check.c" "${session_time_runner}"
          spec/vectors/session/time_sync.yaml
  WORKING_DIRECTORY "${R2S_REPO_ROOT}"
  DEPENDS "${R2S_REPO_ROOT}/spec/vectors/session/time_sync.yaml" "${R2S_RUNNER_TOOL}"
  VERBATIM)
add_executable(vectors_session_time vectors/session_time_check.c "${session_time_runner}")
target_compile_options(vectors_session_time PRIVATE ${R2S_TEST_WARNINGS})
target_compile_definitions(vectors_session_time PRIVATE R2S_TICK_HZ=1000000)
target_link_libraries(vectors_session_time PRIVATE r2s_timeonly_support)
add_test(NAME vectors_session_time COMMAND vectors_session_time)

# The exchange replay runs the host-giveup transcripts the conforming
# session passes byte for byte. The transcripts carry the exchange only:
# the harness handshakes first with the tables the exchange names, and a
# lost host frame is not fed, so the real MCU receiver runs over the
# sender's give-up. The reenactment lives in
# vectors/session_recv_check.c. The replay links the exchange build above,
# whose tick the transcripts pin, so it cannot use the shared support
# library and registers by hand.
set(R2S_SESSION_RECV_NAMES param_set_after_host_giveup service_after_host_giveup
                            action_after_host_giveup)
set(R2S_SESSION_RECV_PATHS)
foreach(name ${R2S_SESSION_RECV_NAMES})
  set(path "${R2S_REPO_ROOT}/spec/vectors/session/${name}.yaml")
  file(RELATIVE_PATH rel "${R2S_REPO_ROOT}" "${path}")
  list(APPEND R2S_SESSION_RECV_FILES "${rel}")
  list(APPEND R2S_SESSION_RECV_PATHS "${path}")
endforeach()
set(session_recv_runner "${CMAKE_CURRENT_BINARY_DIR}/vectors_session_recv_runner.c")
add_custom_command(
  OUTPUT "${session_recv_runner}"
  COMMAND Python3::Interpreter "${R2S_RUNNER_TOOL}" vectors session
          "${CMAKE_CURRENT_SOURCE_DIR}/vectors/session_recv_check.c" "${session_recv_runner}"
          ${R2S_SESSION_RECV_FILES}
  WORKING_DIRECTORY "${R2S_REPO_ROOT}"
  DEPENDS ${R2S_SESSION_RECV_PATHS} "${R2S_RUNNER_TOOL}"
  VERBATIM)
add_executable(vectors_session_recv vectors/session_recv_check.c "${session_recv_runner}")
target_compile_options(vectors_session_recv PRIVATE ${R2S_TEST_WARNINGS})
target_compile_definitions(vectors_session_recv PRIVATE R2S_TICK_HZ=1000000)
target_link_libraries(vectors_session_recv PRIVATE r2s_session_full_support)
add_test(NAME vectors_session_recv COMMAND vectors_session_recv)

# Every session transcript is either replayed above or owned by the host
# runner, so a new transcript stops the configure step instead of landing
# silently unrun. The refused HELLOs open with HELLOs no conforming firmware
# sends; bridge/r2s_bridge/test/test_session.cpp replays them through the
# host session instead, as it replays the parameter, service and action
# transcripts through the host side of each exchange. The full and time
# replays above cover the MCU side; the core unit tests pin the mechanisms
# underneath. The time transcript pins the host's own PING
# schedule and the CORRECTION it sends; the MCU half of that exchange is
# covered by the time vectors and test_time.c instead of a second replay.
# The parameter transcripts exercise the host side of the parameter walk
# and the reliable channel; the bridge session tests of X4 (reliable
# channel) and X5 (parameters) replay them. The service and action
# transcripts exercise the host side of their walks and exchanges; the
# bridge session tests of X6 (services) replay the service walk, the
# service call and the service refusal, and of X10c/X10d (actions) the
# action walks. The transcripts stay host-owned: the core tests pin the
# MCU side of each exchange. The host-giveup transcripts are shared both
# ways: the exchange replay above runs the real MCU receiver over the
# give-up, and the same bridge helpers run the real host sender.
set(R2S_SESSION_HOST_NAMES
  refused_hello
  time_sync
  version_mismatch
  nul_name_refused
  param_walk
  param_walk_bounded
  param_walk_retry
  param_nul_name_refused
  param_set_reliable
  param_set_giveup
  param_set_after_giveup
  param_rehandshake
  service_walk
  service_walk_bounded
  service_call
  service_after_giveup
  service_request_busy
  service_response_busy
  service_not_connected
  action_walk
  action_walk_bounded
  action_goal
  action_after_giveup
  action_cancel
  action_second_goal
  action_reset_abort
  param_set_after_host_giveup
  service_after_host_giveup
  action_after_host_giveup)
file(GLOB R2S_SESSION_ALL_PATHS CONFIGURE_DEPENDS "${R2S_REPO_ROOT}/spec/vectors/session/*.yaml")
foreach(path ${R2S_SESSION_ALL_PATHS})
  get_filename_component(stem "${path}" NAME_WE)
  if(NOT stem IN_LIST R2S_SESSION_REPLAY_NAMES AND NOT stem IN_LIST R2S_SESSION_RECV_NAMES
    AND NOT stem IN_LIST R2S_SESSION_HOST_NAMES AND NOT stem IN_LIST R2S_SESSION_FULL_NAMES)
    message(FATAL_ERROR "spec/vectors/session/${stem}.yaml is neither replayed nor host-owned: "
                        "add it to a list with the test that runs it")
  endif()
endforeach()
if(NOT time_sync IN_LIST R2S_SESSION_HOST_NAMES)
  message(FATAL_ERROR "spec/vectors/session/time_sync.yaml lost its host owner")
endif()

# Every vector kind with files is either run above or listed here with the
# ticket that adds its C check, so a kind with files but no check stops the
# configure step instead of landing silently unrun.
set(R2S_VECTOR_KINDS_PENDING)
file(GLOB kind_dirs LIST_DIRECTORIES true "${R2S_REPO_ROOT}/spec/vectors/*")
foreach(dir ${kind_dirs})
  get_filename_component(kind "${dir}" NAME)
  file(GLOB files "${dir}/*.yaml")
  if(NOT IS_DIRECTORY "${dir}" OR NOT files OR kind IN_LIST R2S_VECTOR_KINDS)
    continue()
  endif()
  set(ticket "")
  foreach(entry ${R2S_VECTOR_KINDS_PENDING})
    string(REPLACE ":" ";" pair "${entry}")
    list(GET pair 0 pending_kind)
    if(pending_kind STREQUAL kind)
      list(GET pair 1 ticket)
    endif()
  endforeach()
  if(ticket)
    message(STATUS "spec/vectors/${kind}: not run by the C core until ${ticket}")
  else()
    message(FATAL_ERROR "spec/vectors/${kind} has vectors but no C check; add one or list the kind as pending")
  endif()
endforeach()
