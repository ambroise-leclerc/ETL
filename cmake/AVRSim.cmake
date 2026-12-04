# Target tests run on simavr. Each program of test/avr (and some isolated libstd suites) prints on the
# simulator console or UART; tools/run_avr_sim.py compares that output with test/avr/expected.
set(ETL_SIM_MCUS atmega328p attiny84)
if (NOT ETL_AVR_MCU IN_LIST ETL_SIM_MCUS)
    message(FATAL_ERROR "ETL_BUILD_AVR_SIM supports ${ETL_SIM_MCUS} (got '${ETL_AVR_MCU}').")
endif()

find_program(ETL_SIMAVR NAMES simavr)
find_path(ETL_SIMAVR_INCLUDE_DIR avr/avr_mcu_section.h PATHS /usr/include /usr/local/include PATH_SUFFIXES simavr
          NO_CMAKE_FIND_ROOT_PATH)
if (NOT ETL_SIMAVR OR NOT ETL_SIMAVR_INCLUDE_DIR)
    message(FATAL_ERROR "ETL_BUILD_AVR_SIM requires simavr and its headers (Debian/Ubuntu: simavr libsimavr-dev), "
                        "or -DETL_SIMAVR=... -DETL_SIMAVR_INCLUDE_DIR=...")
endif()
find_package(Python3 REQUIRED COMPONENTS Interpreter)
enable_language(C)
if (PROJECT_IS_TOP_LEVEL)
    include(CTest)
endif()

# etl_add_avr_sim_test(<name> <source>... [VCD <port> <values>])
function(etl_add_avr_sim_test name)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "" "" "VCD")
    set(target etl_avr_sim_${name})
    add_executable(${target} ${ARG_UNPARSED_ARGUMENTS} ${PROJECT_SOURCE_DIR}/test/avr/sim_mcu.c)
    target_link_libraries(${target} PRIVATE etl)
    target_include_directories(${target} SYSTEM BEFORE PRIVATE ${PROJECT_SOURCE_DIR}/libstd/include/c++/v1)
    set_source_files_properties(${PROJECT_SOURCE_DIR}/test/avr/sim_mcu.c PROPERTIES
        INCLUDE_DIRECTORIES ${ETL_SIMAVR_INCLUDE_DIR})
    target_compile_definitions(${target} PRIVATE F_CPU=${ETL_AVR_F_CPU} ETL_HARNESS_SIM ETL_SIM_MCU="${ETL_AVR_MCU}")
    target_compile_options(${target} PRIVATE -Os -ffunction-sections -fdata-sections
        $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> $<$<COMPILE_LANGUAGE:CXX>:-Wno-literal-suffix>)
    # _mmcu anchors the simulator description section, which nothing references. The section is placed
    # outside the flash image: between .text and .data, simavr would load .data at the wrong address.
    target_link_options(${target} PRIVATE -Wl,--gc-sections -Wl,--undefined=_mmcu -Wl,--section-start=.mmcu=0x910000)
    set_target_properties(${target} PROPERTIES SUFFIX .elf)
    set(vcd_args "")
    if (ARG_VCD)
        list(GET ARG_VCD 0 port)
        list(GET ARG_VCD 1 values)
        target_compile_definitions(${target} PRIVATE ETL_SIM_VCD_PORT=${port} ETL_SIM_VCD_NAME="${port}")
        set(vcd_args --vcd-signal ${port} --vcd-values ${values})
    endif()
    add_test(NAME avr-sim-${name}
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/run_avr_sim.py --simavr ${ETL_SIMAVR}
            --mcu ${ETL_AVR_MCU} --frequency ${ETL_AVR_F_CPU} --elf $<TARGET_FILE:${target}>
            --expected ${PROJECT_SOURCE_DIR}/test/avr/expected/${name}.txt ${vcd_args})
    set_property(DIRECTORY APPEND PROPERTY ETL_AVR_SIM_TARGETS ${target})
endfunction()

set(sim ${PROJECT_SOURCE_DIR}/test/avr)
set(harness_main ${sim}/sim_main.cpp)
# PORTB values the trace must show, in order (see test/avr/gpio.cpp)
etl_add_avr_sim_test(platform ${sim}/platform.cpp ${harness_main})
etl_add_avr_sim_test(gpio ${sim}/gpio.cpp ${harness_main} VCD PORTB 0,1,3,2,0,1,0,1,0,2,0)
etl_add_avr_sim_test(allocation ${sim}/allocation.cpp ${harness_main})
etl_add_avr_sim_test(circular_buffer ${sim}/circular_buffer.cpp ${harness_main})
etl_add_avr_sim_test(interrupts ${sim}/interrupts.cpp ${harness_main})
etl_add_avr_sim_test(integer_sequence ${PROJECT_SOURCE_DIR}/test/libstd/integer_sequence.cpp ${harness_main})
etl_add_avr_sim_test(logical_traits ${PROJECT_SOURCE_DIR}/test/libstd/logical_traits.cpp ${harness_main})
etl_add_avr_sim_test(size_data ${PROJECT_SOURCE_DIR}/test/libstd/size_data.cpp ${harness_main})
if (ETL_AVR_MCU STREQUAL "atmega328p")
    etl_add_avr_sim_test(uart ${sim}/uart.cpp)
endif()

# README promise: single-bit pin operations compile to sbi / cbi, without read-modify-write
add_library(etl_avr_sim_codegen OBJECT ${sim}/codegen.cpp)
target_link_libraries(etl_avr_sim_codegen PRIVATE etl)
target_include_directories(etl_avr_sim_codegen SYSTEM BEFORE PRIVATE ${PROJECT_SOURCE_DIR}/libstd/include/c++/v1)
target_compile_definitions(etl_avr_sim_codegen PRIVATE F_CPU=${ETL_AVR_F_CPU})
target_compile_options(etl_avr_sim_codegen PRIVATE -Os -Wno-literal-suffix)
find_program(ETL_AVR_OBJDUMP NAMES avr-objdump REQUIRED)
find_program(ETL_AVR_SIZE NAMES avr-size REQUIRED)
add_test(NAME avr-sim-codegen
    COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/check_avr_codegen.py --objdump ${ETL_AVR_OBJDUMP}
        --object $<TARGET_OBJECTS:etl_avr_sim_codegen>)

get_property(sim_targets DIRECTORY PROPERTY ETL_AVR_SIM_TARGETS)
set(sim_elfs "")
foreach(target ${sim_targets})
    list(APPEND sim_elfs $<TARGET_FILE:${target}>)
endforeach()
add_test(NAME avr-sim-size
    COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/check_avr_sizes.py --size ${ETL_AVR_SIZE}
        --budgets ${sim}/size_budgets.json --mcu ${ETL_AVR_MCU} ${sim_elfs})

# simavr 1.6 loads .text followed by .data and ignores any other flash section. The default linker script
# leaves the exception tables of the full profile in a section of their own, between the two: the initial
# values of .data would be loaded at the wrong address. These programs are linked with a copy of the
# default script that places the tables in .text.
execute_process(COMMAND ${CMAKE_CXX_COMPILER} -mmcu=${ETL_AVR_MCU} -nostartfiles -nostdlib -Wl,--verbose
                        -o ${CMAKE_CURRENT_BINARY_DIR}/etl_sim_probe.elf
                OUTPUT_VARIABLE linker_output ERROR_QUIET)
string(REGEX REPLACE "^.*\n=+\n(.*)\n=+\n.*$" "\\1" linker_script "${linker_output}")
set(progmem_rule "*(.progmem.gcc*)")
string(FIND "${linker_script}" "${progmem_rule}" progmem_position)
if (linker_script STREQUAL linker_output OR progmem_position EQUAL -1)
    message(FATAL_ERROR "Cannot derive the simulator linker script from the default one.")
endif()
string(REPLACE "${progmem_rule}" "${progmem_rule}\n    *(.gcc_except_table .gcc_except_table.*)" linker_script
       "${linker_script}")
set(ETL_SIM_LINKER_SCRIPT ${CMAKE_CURRENT_BINARY_DIR}/etl_sim.ld)
file(WRITE ${ETL_SIM_LINKER_SCRIPT} "${linker_script}\n")

# ETLStd scenarios (test/avr/std), linked to one profile only: etlstd-sim-<scenario>-<profile>
function(etl_add_etlstd_sim_test scenario profile)
    if (profile STREQUAL "minimal")
        set(library ETL::StdMinimal)
    else()
        set(library ETL::StdFull)
    endif()
    if (NOT TARGET ${library})
        return()
    endif()
    set(target etlstd_sim_${scenario}_${profile})
    add_executable(${target} ${sim}/std/${scenario}.cpp ${ARGN} ${sim}/sim_mcu.c)
    target_link_libraries(${target} PRIVATE ${library})
    target_compile_definitions(${target} PRIVATE F_CPU=${ETL_AVR_F_CPU} ETL_HARNESS_SIM ETL_SIM_MCU="${ETL_AVR_MCU}")
    target_compile_options(${target} PRIVATE -Os -ffunction-sections -fdata-sections
        $<$<COMPILE_LANGUAGE:CXX>:-Wno-literal-suffix>)
    target_link_options(${target} PRIVATE -Wl,--gc-sections -Wl,--undefined=_mmcu -Wl,--section-start=.mmcu=0x910000
        "-Wl,-Map,${PROJECT_BINARY_DIR}/${target}.map")
    if (profile STREQUAL "full")
        # LINK_FLAGS precedes the inherited options: profile.ld inserts into this script, which must come first
        set_property(TARGET ${target} APPEND_STRING PROPERTY LINK_FLAGS " -Wl,-T,${ETL_SIM_LINKER_SCRIPT}")
    endif()
    set_target_properties(${target} PROPERTIES SUFFIX .elf)
    add_test(NAME etlstd-sim-${scenario}-${profile}
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/run_avr_sim.py --simavr ${ETL_SIMAVR}
            --mcu ${ETL_AVR_MCU} --frequency ${ETL_AVR_F_CPU} --elf $<TARGET_FILE:${target}>
            --timeout 30 # below the CTest timeout of CI, so that the partial output of a hung program is printed
            --expected ${sim}/expected/std_${scenario}.txt --link-map ${PROJECT_BINARY_DIR}/${target}.map)
endfunction()

if (NOT TARGET ETL::StdMinimal)
    message(FATAL_ERROR "ETL_BUILD_AVR_SIM requires ETL_BUILD_STD=ON.")
endif()
foreach(profile minimal full)
    etl_add_etlstd_sim_test(atomic ${profile} ${harness_main})
    etl_add_etlstd_sim_test(chrono ${profile} ${harness_main})
    etl_add_etlstd_sim_test(termination ${profile})
    # The full profile throws from operator new and the containers: its unwinder does not fit in an ATtiny84
    if (profile STREQUAL "minimal" OR ETL_AVR_MCU STREQUAL "atmega328p")
        etl_add_etlstd_sim_test(allocation ${profile} ${harness_main})
        etl_add_etlstd_sim_test(ownership ${profile} ${harness_main})
    endif()
endforeach()
if (ETL_AVR_MCU STREQUAL "atmega328p")
    etl_add_etlstd_sim_test(exception_rtti full ${harness_main})
endif()
