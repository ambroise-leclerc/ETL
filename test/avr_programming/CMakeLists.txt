cmake_minimum_required(VERSION 3.25)
project(AVRProgramming LANGUAGES CXX)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/AVRProgramming.cmake)

# A UPDI part is described by named fuses and, on the AVR Dx, a lock key of four bytes: its fixture is the example of
# docs/programming.md
if (ETL_AVR_MCU MATCHES "^(attiny1616|avr128da48)$")
    add_executable(firmware ../../examples/avr/fuses_${ETL_AVR_MCU}.cpp)
else()
    add_executable(firmware firmware.cpp)
endif()
target_compile_options(firmware PRIVATE -Os)
if (WITH_DATA)
    target_compile_definitions(firmware PRIVATE WITH_DATA)
endif()
etl_avr_add_programming_targets(firmware)
