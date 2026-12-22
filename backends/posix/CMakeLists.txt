# Linux backend, based on termios.
find_package(Threads REQUIRED)

add_library(pl_serial_posix STATIC pl_serial_posix.c)
add_library(pl::serial_posix ALIAS pl_serial_posix)
target_include_directories(pl_serial_posix PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(pl_serial_posix PUBLIC pl::serial Threads::Threads PRIVATE pl_serial_warnings)
# CRTSCTS, CMSPAR and the TIOC requests are extensions to POSIX.
target_compile_definitions(pl_serial_posix PRIVATE _DEFAULT_SOURCE)

if(PROJECT_IS_TOP_LEVEL)
    pl_serial_check_headers(pl::serial_posix pl_serial_posix.h)
endif()

if(PL_SERIAL_BUILD_TESTS)
    foreach(test IN ITEMS test_pl_serial_posix test_pl_serial_posix_driver)
        pl_serial_add_test(${test} LIBRARIES pl::serial_posix)
        # Required for ptsname_r().
        target_compile_definitions(${test} PRIVATE _GNU_SOURCE)
        set_tests_properties(${test} PROPERTIES TIMEOUT 60)
    endforeach()
    pl_serial_add_assert_test(test_pl_serial_posix_asserts LIBRARIES pl::serial_posix
        CASES start_reopened_device open_null_ctx open_null_path close_null_ctx)
    if(TARGET test_pl_serial_posix_asserts)
        target_compile_definitions(test_pl_serial_posix_asserts PRIVATE _GNU_SOURCE)
    endif()
endif()
