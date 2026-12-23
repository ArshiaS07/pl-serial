# Platform-independent core.
add_library(pl_serial STATIC pl_serial.c)
add_library(pl::serial ALIAS pl_serial)
target_include_directories(pl_serial PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(pl_serial PUBLIC c_std_11)
target_link_libraries(pl_serial PUBLIC pl::ringbuf PRIVATE pl_serial_warnings)

if(PROJECT_IS_TOP_LEVEL)
    pl_serial_check_headers(pl::serial pl_serial.h pl_serial_backend.h)
endif()

if(PL_SERIAL_BUILD_TESTS)
    pl_serial_add_test(test_pl_serial SOURCES test_fake_backend.c LIBRARIES pl::serial)
    pl_serial_add_assert_test(test_pl_serial_asserts SOURCES test_fake_backend.c
        LIBRARIES pl::serial
        CASES init_null_port init_null_backend init_null_buffers init_rx_size_6 init_tx_size_6
              configure_null_port configure_null_config configure_running
              configure_9_bits_rx_unaligned configure_9_bits_tx_unaligned
              configure_9_bits_rx_size_1 configure_9_bits_tx_size_1 start_null_port
              start_unconfigured start_after_unsupported_config start_after_invalid_config
              start_running stop_null_port stop_stopped running_null_port write_null_port
              write_stopped write_null_src write_all_null_port write_all_stopped read_null_port
              read_null_dst rx_count_null_port tx_space_null_port tx_idle_null_port
              tx_idle_stopped caps_null_port callback_set_null_port callback_set_running
              callback_set_no_events stats_null_port stats_null_stats fault_null_port
              count_null_port count_kind_out_of_range notify_null_port backend_fault_null_port
              lines_available_null_port lines_get_null_port lines_get_null_lines
              lines_set_null_port start_after_line_error rs485_set_null_port rs485_set_null_config
              rs485_set_running break_set_null_port break_set_stopped rx_discard_null_port
              tx_discard_null_port tx_discard_stopped tx_drop_null_port)

    if(PL_SERIAL_CXX)
        pl_serial_add_test(test_pl_serial_cxx CXX SOURCES test_fake_backend.c LIBRARIES pl::serial)
    endif()

    # Concurrent backend. The timeout detects lost characters.
    if(NOT CMAKE_CROSSCOMPILING)
        find_package(Threads REQUIRED)
        pl_serial_add_test(test_pl_serial_threads LIBRARIES pl::serial Threads::Threads)
        set_tests_properties(test_pl_serial_threads PROPERTIES TIMEOUT 60)
    endif()
endif()
