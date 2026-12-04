cmake_minimum_required(VERSION 3.25)
project(AVRProgramming LANGUAGES CXX)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/AVRProgramming.cmake)

add_executable(firmware firmware.cpp)
target_compile_options(firmware PRIVATE -Os)
if (WITH_DATA)
    target_compile_definitions(firmware PRIVATE WITH_DATA)
endif()
etl_avr_add_programming_targets(firmware)
