# The host tests, a CMake project of their own: python test/run_tests.py builds
# and runs them. The CMakeLists.txt at the top of the repository is the one for
# your application, and has nothing of the tests.
cmake_minimum_required(VERSION 3.16)
project(nmea_tests LANGUAGES C)
enable_testing()

# Unity is vendored in test/unity. It is third party code, so it is built as its
# own target and is deliberately left out of this project's -Werror.
add_library(unity STATIC unity/unity.c)
target_include_directories(unity PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/unity)

# Builds a test file with nmea.c compiled for the settings given, and registers
# it with CTest. With none, the shipped nmea_config.h is used as it is, and with
# some, they replace it. The stub main.h stands in for your project's. nmea never
# waits, so it needs no RTOS and no osal.
function(nmea_suite name file)
    set(target test_nmea_${name})

    add_executable(${target} ${file} ../src/nmea.c)
    target_include_directories(${target} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
        ${CMAKE_CURRENT_SOURCE_DIR}/stub)
    target_link_libraries(${target} PRIVATE unity)
    target_compile_features(${target} PRIVATE c_std_11)

    if(NOT WIN32)
        target_link_libraries(${target} PRIVATE m)
    endif()

    if(ARGN)
        # The guard of nmea_config.h, so that file is skipped.
        target_compile_definitions(${target} PRIVATE NMEA_CONFIG_H ${ARGN})
    endif()

    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wpedantic -Werror -Wundef -Wformat -Wformat-security)
    endif()

    # A fault that never lets the reading loop end fails here, not hangs.
    add_test(NAME nmea_${name} COMMAND ${target})
    set_tests_properties(nmea_${name} PROPERTIES TIMEOUT 30)
endfunction()

set(groups GNSS ACCURACY SATELLITES HEADING WATER WIND WEATHER ROUTE)

# The receiver itself, as it ships and with every group on.
set(all NMEA_SATELLITES_MAX=32)
foreach(group ${groups})
    list(APPEND all NMEA_USE_${group}=1)
endforeach()

nmea_suite(shipped test_nmea.c)
nmea_suite(all test_nmea.c ${all})

# The sentences, the same two ways, and with each group alone.
nmea_suite(groups_shipped test_groups.c)
nmea_suite(groups_all test_groups.c ${all})

foreach(alone ${groups})
    set(settings NMEA_SATELLITES_MAX=255)
    foreach(group ${groups})
        if(group STREQUAL alone)
            list(APPEND settings NMEA_USE_${group}=1)
        else()
            list(APPEND settings NMEA_USE_${group}=0)
        endif()
    endforeach()

    string(TOLOWER ${alone} name)
    nmea_suite(groups_${name} test_groups.c ${settings})
endforeach()
