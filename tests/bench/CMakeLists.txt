# Hardware test bench, host side. Not registered with CTest because it requires a target.
add_executable(pl_serial_bench pl_serial_bench.c)
target_link_libraries(pl_serial_bench PRIVATE pl::serial_posix pl::crc pl_serial_warnings)
# Required for clock_gettime() and nanosleep().
target_compile_definitions(pl_serial_bench PRIVATE _DEFAULT_SOURCE)
