# ATmega128A backend. Enabled by PL_SERIAL_AVR, requires the option -mmcu=atmega128a.
add_library(pl_serial_avr STATIC pl_serial_avr.c)
add_library(pl::serial_avr ALIAS pl_serial_avr)
target_include_directories(pl_serial_avr PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(pl_serial_avr PUBLIC pl::serial PRIVATE pl_serial_warnings)

if(PROJECT_IS_TOP_LEVEL)
    pl_serial_check_headers(pl::serial_avr pl_serial_avr.h)
endif()
