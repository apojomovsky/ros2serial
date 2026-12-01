# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

# The Arduino port as a ROS package: install-only, so r2s-gen stages the
# port glue from the installed share when it assembles an Arduino library.
# The port's own host test and build script stay checkout-only.
cmake_minimum_required(VERSION 3.22)
project(r2s_arduino)

find_package(ament_cmake QUIET)

install(FILES r2s_arduino_port.h r2s_arduino_port.cpp
  DESTINATION share/${PROJECT_NAME}/ports/arduino)

# The IDE example sketches ride along in a source build, so a sourced
# workspace stages the same library the checkout builds. A bloom build has
# no checkout siblings, so the guard leaves them out there.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../examples/arduino_hello")
  file(GLOB R2S_ARDUINO_EXAMPLES
    RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/../../examples"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../examples/arduino_*")
  foreach(example ${R2S_ARDUINO_EXAMPLES})
    if(IS_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../examples/${example}")
      install(DIRECTORY "../../examples/${example}"
        DESTINATION share/${PROJECT_NAME}/examples)
    endif()
  endforeach()
endif()

if(ament_cmake_FOUND)
  ament_package()
endif()
