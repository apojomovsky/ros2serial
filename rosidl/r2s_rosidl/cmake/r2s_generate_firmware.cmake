# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# Generate firmware sources from r2s.yaml during the build.
#
#   r2s_generate_firmware(CONFIG <r2s.yaml> [MSG_PATHS <dir>...] [OUTPUT_DIR <dir>])
#
# Runs `r2s-gen generate --layout cmake` on the config at build time and
# writes r2s_generated.h, r2s_generated.c, CMakeLists.txt and r2s_sources.txt
# under OUTPUT_DIR.
# CONFIG is required; a relative path reads from the caller's source directory.
# The wrapper names the config in the generated banners as a label relative
# to the caller's source directory, so the files stay byte-identical across
# checkouts instead of carrying the build's absolute config path.
# Each MSG_PATHS entry is a directory of message packages, passed verbatim as
# --msg-path; a relative entry reads from the caller's source directory. The
# default is the caller's parent directory when the caller holds a msg/, srv/
# or action/ directory, so a package's own interfaces resolve without spelling
# it out, and is empty otherwise, so a package with only standard messages
# passes no extra search path. OUTPUT_DIR defaults to `r2s_generated` under the
# caller's build directory. The driving target derives from OUTPUT_DIR's path
# under the build directory, so two calls need distinct OUTPUT_DIRs to share
# one package. Regeneration follows the config, every .msg/.srv/.action file
# the generator read, and the generator itself: the command writes a depfile
# the build consumes, and the generator program is an explicit dependency, so
# a reinstall reruns generation too. A bad config fails the build with
# r2s-gen's own message.
function(r2s_generate_firmware)
  cmake_parse_arguments(ARG "" "CONFIG;OUTPUT_DIR" "MSG_PATHS" ${ARGN})
  if(NOT ARG_CONFIG)
    message(FATAL_ERROR "r2s_generate_firmware requires CONFIG <r2s.yaml>")
  endif()
  if(IS_ABSOLUTE "${ARG_CONFIG}")
    set(_config "${ARG_CONFIG}")
  else()
    set(_config "${CMAKE_CURRENT_SOURCE_DIR}/${ARG_CONFIG}")
  endif()
  if(NOT EXISTS "${_config}")
    message(FATAL_ERROR "r2s_generate_firmware found no config at ${_config}")
  endif()
  file(RELATIVE_PATH _label "${CMAKE_CURRENT_SOURCE_DIR}" "${_config}")

  if(ARG_OUTPUT_DIR)
    set(_out "${ARG_OUTPUT_DIR}")
  else()
    set(_out "${CMAKE_CURRENT_BINARY_DIR}/r2s_generated")
  endif()
  if(NOT IS_ABSOLUTE "${_out}")
    set(_out "${CMAKE_CURRENT_BINARY_DIR}/${_out}")
  endif()

  if(ARG_MSG_PATHS)
    set(_dirs ${ARG_MSG_PATHS})
  elseif(
    IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/msg"
    OR IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/srv"
    OR IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/action"
  )
    get_filename_component(_parent "${CMAKE_CURRENT_SOURCE_DIR}" DIRECTORY)
    set(_dirs "${_parent}")
  endif()
  set(_paths "")
  set(_watched "")
  foreach(_dir IN LISTS _dirs)
    if(IS_ABSOLUTE "${_dir}")
      set(_abs "${_dir}")
    else()
      set(_abs "${CMAKE_CURRENT_SOURCE_DIR}/${_dir}")
    endif()
    if(NOT IS_DIRECTORY "${_abs}")
      message(FATAL_ERROR "r2s_generate_firmware found no message directory at ${_abs}")
    endif()
    list(APPEND _paths "--msg-path" "${_abs}")
    file(GLOB_RECURSE _found CONFIGURE_DEPENDS "${_abs}/*.msg" "${_abs}/*.srv" "${_abs}/*.action")
    list(APPEND _watched ${_found})
  endforeach()

  # The workspace's installed generator first, then the underlay and PATH:
  # ament_python stages the script under lib/<package>, off the default search.
  if(NOT R2S_GEN_EXECUTABLE)
    set(_prefixes ${CMAKE_PREFIX_PATH})
    if(DEFINED ENV{AMENT_PREFIX_PATH})
      string(REPLACE ":" ";" _env_prefixes "$ENV{AMENT_PREFIX_PATH}")
      list(APPEND _prefixes ${_env_prefixes})
    endif()
    find_program(
      R2S_GEN_EXECUTABLE
      NAMES r2s-gen
      HINTS ${_prefixes}
      PATH_SUFFIXES lib/r2s_gen bin)
  endif()
  if(NOT R2S_GEN_EXECUTABLE)
    message(FATAL_ERROR "r2s_generate_firmware found no r2s-gen program (build the r2s_gen package)")
  endif()

  # The build interpreter runs the script, not its baked shebang: colcon
  # installs the script for the Python that runs colcon itself, which may not
  # see the generator's dependencies, while the build environment does.
  find_package(Python3 COMPONENTS Interpreter REQUIRED)

  set(_outputs "${_out}/r2s_generated.h" "${_out}/r2s_generated.c" "${_out}/CMakeLists.txt" "${_out}/r2s_sources.txt")
  set(_depfile "${_out}.d")
  add_custom_command(
    OUTPUT ${_outputs}
    COMMAND ${Python3_EXECUTABLE} ${R2S_GEN_EXECUTABLE} generate --config "${_config}" --out "${_out}" --layout cmake ${_paths} --source-label "${_label}" --depfile "${_depfile}"
    DEPENDS "${_config}" ${_watched} ${R2S_GEN_EXECUTABLE}
    DEPFILE "${_depfile}"
    COMMENT "Generating firmware sources from ${_config}"
    VERBATIM)
  file(RELATIVE_PATH _rel "${CMAKE_CURRENT_BINARY_DIR}" "${_out}")
  if(_rel STREQUAL "")
    set(_rel "${PROJECT_NAME}_r2s_generated")
  endif()
  string(MAKE_C_IDENTIFIER "${_rel}" _target)
  if(_target MATCHES "^[0-9]")
    set(_target "_${_target}")
  endif()
  if(TARGET ${_target})
    message(FATAL_ERROR "r2s_generate_firmware target ${_target} is taken; give each call its own OUTPUT_DIR")
  endif()
  add_custom_target(${_target} ALL DEPENDS ${_outputs})
endfunction()
