# Helper functions for header checks and tests.

# pl_serial_check_headers(<target> <header>...)
#
# Compiles each header as a separate translation unit to verify that it is self-contained. If
# PL_SERIAL_CXX is set, headers are also compiled as C++.
function(pl_serial_check_headers target)
    foreach(header IN LISTS ARGN)
        cmake_path(GET header STEM stem)
        set(sources ${CMAKE_CURRENT_BINARY_DIR}/header_check/${stem}.c)
        if(PL_SERIAL_CXX)
            list(APPEND sources ${CMAKE_CURRENT_BINARY_DIR}/header_check/${stem}.cpp)
        endif()
        foreach(source IN LISTS sources)
            file(CONFIGURE OUTPUT ${source} CONTENT "#include \"${header}\"\n")
        endforeach()
        add_library(${stem}_header_check OBJECT ${sources})
        target_link_libraries(${stem}_header_check PRIVATE ${target} pl_serial_warnings)
    endforeach()
endfunction()

# pl_serial_add_test(<name> [CXX] [SOURCES <file>...] [LIBRARIES <target>...])
#
# Adds a test built from <name>.c, or <name>.cpp with CXX. On targets, tools::test_support provides
# startup code and exit reporting, and the test is run by CMAKE_CROSSCOMPILING_EMULATOR.
function(pl_serial_add_test name)
    cmake_parse_arguments(PARSE_ARGV 1 arg "CXX" "" "SOURCES;LIBRARIES")
    if(arg_CXX)
        add_executable(${name} ${name}.cpp ${arg_SOURCES})
    else()
        add_executable(${name} ${name}.c ${arg_SOURCES})
    endif()
    target_link_libraries(${name} PRIVATE pl::check pl_serial_warnings ${arg_LIBRARIES})
    if(TARGET tools::test_support)
        target_link_libraries(${name} PRIVATE tools::test_support)
    endif()
    add_test(NAME ${name} COMMAND ${name})
endfunction()

# pl_serial_add_assert_test(<name> CASES <case>... [SOURCES <file>...] [LIBRARIES <target>...])
#
# Adds one test per case, run as "<name> <case>". A test passes if an assertion fails. Host only.
function(pl_serial_add_assert_test name)
    if(CMAKE_CROSSCOMPILING)
        return()
    endif()
    cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "CASES;SOURCES;LIBRARIES")
    add_executable(${name} ${name}.c ${arg_SOURCES})
    target_link_libraries(${name} PRIVATE pl::check pl_serial_warnings ${arg_LIBRARIES})
    foreach(case IN LISTS arg_CASES)
        add_test(NAME ${name}_${case} COMMAND ${name} ${case})
        set_tests_properties(${name}_${case} PROPERTIES
                             PASS_REGULAR_EXPRESSION "Assertion .* failed")
    endforeach()
endfunction()
