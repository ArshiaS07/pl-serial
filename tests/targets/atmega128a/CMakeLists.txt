# Hardware test of the AVR backend on an ATmega128A with an 8 MHz crystal.
cmake_minimum_required(VERSION 3.25)
project(bench_atmega128a LANGUAGES C)

set(PL_SERIAL_AVR ON)
set(PL_SERIAL_WARNINGS_AS_ERRORS ON)
set(repository ${CMAKE_CURRENT_SOURCE_DIR}/../../..)
add_subdirectory(${repository} pl-serial)

add_executable(bench_target
    bench_target.c
    # 16-bit atomic access, not provided by avr-libc
    ${repository}/external/embedded-tools/targets/avr/atomic.c)
target_compile_features(bench_target PRIVATE c_std_11)
target_include_directories(bench_target PRIVATE ../uno)
target_compile_definitions(bench_target PRIVATE F_CPU=8000000UL)
target_compile_options(bench_target PRIVATE -Wall -Wextra -Wshadow -Werror)
target_link_libraries(bench_target PRIVATE pl::serial_avr)
add_custom_command(TARGET bench_target POST_BUILD
    COMMAND avr-objcopy -O ihex -R .eeprom $<TARGET_FILE:bench_target> bench_target.hex
    BYPRODUCTS bench_target.hex)
