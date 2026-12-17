cmake_minimum_required(VERSION 3.16)

# For a CMake project that does not use libnima. In your CMakeLists.txt:
#
#   add_subdirectory(nmea)
#   target_link_libraries(${CMAKE_PROJECT_NAME} nimaltd::nmea)
#
# INTERFACE on purpose, the same kind of target libnima writes: nmea.c is
# compiled as part of your own target, so it finds main.h and the HAL with your
# include paths and defines. The host tests are a project of their own, in test/.

add_library(nmea_lib INTERFACE)
add_library(nimaltd::nmea ALIAS nmea_lib)

target_sources(nmea_lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src/nmea.c)
target_include_directories(nmea_lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(nmea_lib INTERFACE c_std_11)
