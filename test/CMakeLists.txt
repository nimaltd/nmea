# The host tests, a CMake project of their own: python test/run_tests.py builds
# and runs them. The CMakeLists.txt at the top of the repository is the one for
# your application, and has nothing of the tests.
cmake_minimum_required(VERSION 3.16)
project(nmea_tests LANGUAGES C)
enable_testing()

# nmea as the tests build it. The stub main.h stands in for your project's.
# nmea never waits, so it needs no RTOS and no osal, and it has no settings,
# so there is one build.
add_library(nmea STATIC ../src/nmea.c)
target_include_directories(nmea PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/stub)
target_compile_features(nmea PUBLIC c_std_11)

# Unity is vendored in test/unity. It is third party code, so it is built as its
# own target and is deliberately left out of this project's -Werror.
add_library(unity STATIC unity/unity.c)
target_include_directories(unity PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/unity)

# The test file has a UART and a DMA of its own.
add_executable(test_nmea test_nmea.c)
target_link_libraries(test_nmea PRIVATE nmea unity)

if(NOT WIN32)
    target_link_libraries(test_nmea PRIVATE m)
endif()

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set(NMEA_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wundef -Wformat -Wformat-security)
    target_compile_options(nmea PRIVATE ${NMEA_WARNINGS})
    target_compile_options(test_nmea PRIVATE ${NMEA_WARNINGS})
endif()

# A fault that never lets the reading loop end fails here, not hangs.
add_test(NAME nmea COMMAND test_nmea)
set_tests_properties(nmea PROPERTIES TIMEOUT 30)
