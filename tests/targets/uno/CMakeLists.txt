# Peer of the port under test on an Arduino Uno. Independent of pl-serial.
cmake_minimum_required(VERSION 3.25)
project(peer LANGUAGES C)

add_executable(peer peer.c)
target_compile_features(peer PRIVATE c_std_11)
target_compile_definitions(peer PRIVATE F_CPU=16000000UL)
target_compile_options(peer PRIVATE -Wall -Wextra -Wshadow -Werror)
add_custom_command(TARGET peer POST_BUILD
    COMMAND avr-objcopy -O ihex -R .eeprom $<TARGET_FILE:peer> peer.hex
    BYPRODUCTS peer.hex)
