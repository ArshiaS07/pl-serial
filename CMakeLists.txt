# pl-serial: portable serial port library.
#
# Targets: pl::serial (core), pl::serial_<backend>. Warnings, sanitizers and tests are private to
# this project and do not affect a parent project.

cmake_minimum_required(VERSION 3.25)
project(pl_serial VERSION 0.1.0 LANGUAGES C)

# Directory scope, does not affect a parent project.
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PL_SERIAL_WARNINGS_AS_ERRORS "Treat warnings in pl-serial's own targets as errors"
       ${PROJECT_IS_TOP_LEVEL})
set(PL_SERIAL_SANITIZERS "" CACHE STRING
    "Sanitizers for pl-serial's tests, e.g. address,undefined or thread")

if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_CROSSCOMPILING)
    set(pl_serial_tests_default ON)
    # C++ is used to verify the headers only.
    set(PL_SERIAL_CXX ON)
    enable_language(CXX)
else()
    set(pl_serial_tests_default OFF)
endif()
option(PL_SERIAL_BUILD_TESTS "Build pl-serial's tests" ${pl_serial_tests_default})
option(PL_SERIAL_AVR "Build the ATmega128A backend" OFF)

if(PL_SERIAL_BUILD_TESTS)
    # Set before pl is added: ThreadSanitizer requires all code to be instrumented.
    if(PL_SERIAL_SANITIZERS)
        add_compile_options(-fsanitize=${PL_SERIAL_SANITIZERS} -fno-sanitize-recover=all
                            -fno-omit-frame-pointer)
        add_link_options(-fsanitize=${PL_SERIAL_SANITIZERS})
    endif()
    enable_testing()
endif()

# Use pl from the parent project if available, otherwise the submodule.
if(NOT TARGET pl::ringbuf)
    add_subdirectory(external/pl)
endif()

# Private to the targets of this project.
add_library(pl_serial_warnings INTERFACE)
target_compile_options(pl_serial_warnings INTERFACE
    -Wall -Wextra -Wshadow -Wdouble-promotion -Wpedantic -Wconversion
    $<$<COMPILE_LANGUAGE:C>:-Wstrict-prototypes>
    $<$<COMPILE_LANGUAGE:C>:-Wmissing-prototypes>
    $<$<BOOL:${PL_SERIAL_WARNINGS_AS_ERRORS}>:-Werror>)

include(cmake/targets.cmake)

add_subdirectory(core)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_subdirectory(backends/posix)
    if(PL_SERIAL_BUILD_TESTS)
        add_subdirectory(tests/bench)
    endif()
endif()
if(PL_SERIAL_STM32_HAL_TARGET)
    add_subdirectory(backends/stm32)
endif()
if(PL_SERIAL_AVR)
    add_subdirectory(backends/avr)
endif()
