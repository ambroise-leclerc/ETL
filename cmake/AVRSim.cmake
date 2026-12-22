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

# simavr only loads .text followed by .data, so a flash section of its own for the exception tables would make it load
# the latter at the wrong address. ETL::StdFull places them in .data when the toolchain supports exceptions; the full
# profile programs of the other toolchains are linked with the same script.
get_property(exceptions_usable GLOBAL PROPERTY ETLSTD_EXCEPTIONS_USABLE)
if (TARGET ETL::StdFull AND NOT exceptions_usable)
    set(ETL_SIM_LINKER_SCRIPT ${CMAKE_CURRENT_BINARY_DIR}/etl_sim.ld)
    etlstd_write_exception_linker_script(${ETL_SIM_LINKER_SCRIPT})
endif()

# ETLStd scenarios (test/avr/std), linked to one profile only: etlstd-sim-<scenario>-<profile>
set(per_profile_outputs new_failure support_exception support_typeinfo)
# Scenarios with checks which throw, and only run where exceptions work: std_<scenario>_exceptions.txt there
set(exception_outputs ownership)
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
    set(source ${sim}/std/${scenario}.cpp)
    if (NOT EXISTS ${source})
        set(source ${PROJECT_SOURCE_DIR}/test/libstd/${scenario}.cpp) # a suite shared with the host
    endif()
    add_executable(${target} ${source} ${ARGN} ${sim}/sim_mcu.c)
    target_link_libraries(${target} PRIVATE ${library})
    target_compile_definitions(${target} PRIVATE F_CPU=${ETL_AVR_F_CPU} ETL_HARNESS_SIM ETL_SIM_MCU="${ETL_AVR_MCU}")
    target_compile_options(${target} PRIVATE -Os -ffunction-sections -fdata-sections
        $<$<COMPILE_LANGUAGE:CXX>:-Wno-literal-suffix>)
    target_link_options(${target} PRIVATE -Wl,--gc-sections -Wl,--undefined=_mmcu -Wl,--section-start=.mmcu=0x910000
        "-Wl,-Map,${PROJECT_BINARY_DIR}/${target}.map")
    set(expected std_${scenario})
    if (scenario IN_LIST per_profile_outputs)
        set(expected std_${scenario}_${profile}) # the profiles do not run the same checks
    endif()
    if (profile STREQUAL "full" AND exceptions_usable)
        target_compile_definitions(${target} PRIVATE ETL_SIM_EXCEPTIONS)
        if (scenario IN_LIST exception_outputs)
            set(expected std_${scenario}_exceptions)
        endif()
    elseif (profile STREQUAL "full")
        # As a library, to follow the inherited -T profile.ld: ld rejects the reverse order
        target_link_libraries(${target} PRIVATE "-Wl,-T,${ETL_SIM_LINKER_SCRIPT}")
        if (scenario STREQUAL "allocation")
            set(expected std_allocation_full) # no exhaustion checks, see test/avr/std/allocation.cpp
        endif()
    endif()
    set_target_properties(${target} PROPERTIES SUFFIX .elf)
    add_test(NAME etlstd-sim-${scenario}-${profile}
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/run_avr_sim.py --simavr ${ETL_SIMAVR}
            --mcu ${ETL_AVR_MCU} --frequency ${ETL_AVR_F_CPU} --elf $<TARGET_FILE:${target}>
            --timeout 30 # below the CTest timeout of CI, so that the partial output of a hung program is printed
            --expected ${sim}/expected/${expected}.txt --link-map ${PROJECT_BINARY_DIR}/${target}.map)
endfunction()

if (NOT TARGET ETL::StdMinimal)
    message(FATAL_ERROR "ETL_BUILD_AVR_SIM requires ETL_BUILD_STD=ON.")
endif()
foreach(profile minimal full)
    etl_add_etlstd_sim_test(atomic ${profile} ${harness_main})
    etl_add_etlstd_sim_test(chrono ${profile} ${harness_main})
    etl_add_etlstd_sim_test(termination ${profile})
    etl_add_etlstd_sim_test(default_panic ${profile})
    etl_add_etlstd_sim_test(program_exit ${profile})
    etl_add_etlstd_sim_test(exit_handlers ${profile})
    etl_add_etlstd_sim_test(static_destruction ${profile})
    etl_add_etlstd_sim_test(static_registration_failure ${profile})
    # The same program, whose static objects do not register: it reaches main
    etl_add_etlstd_sim_test(static_unregistered ${profile})
    if (TARGET etlstd_sim_static_unregistered_${profile})
        set_target_properties(etlstd_sim_static_unregistered_${profile} PROPERTIES ETL_STD_NO_CXA_ATEXIT ON)
    endif()
    etl_add_etlstd_sim_test(quick_exit_handlers ${profile})
    etl_add_etlstd_sim_test(memory_lifetime ${profile} ${harness_main})
    # The suites of the language support headers, shared with the host. In the full profile they throw.
    if (profile STREQUAL "minimal" OR (ETL_AVR_MCU STREQUAL "atmega328p" AND exceptions_usable))
        etl_add_etlstd_sim_test(new_failure ${profile})
        foreach (scenario support_exception support_new support_typeinfo)
            etl_add_etlstd_sim_test(${scenario} ${profile} ${harness_main})
        endforeach()
    endif()
    # The full profile throws from operator new and the containers: its unwinder does not fit in an ATtiny84
    # Its strings, which are in SRAM, leave no heap in the 512 bytes of an ATtiny84
    if (ETL_AVR_MCU STREQUAL "atmega328p")
        etl_add_etlstd_sim_test(stdexcept ${profile} ${harness_main})
    endif()
    if (profile STREQUAL "minimal" OR ETL_AVR_MCU STREQUAL "atmega328p")
        etl_add_etlstd_sim_test(allocation ${profile} ${harness_main})
        etl_add_etlstd_sim_test(ownership ${profile} ${harness_main})
    endif()
endforeach()
# The C++ ABI suites of test/libstd, against the expectations of their host run. The exception ones need a toolchain
# whose exceptions work.
if (ETL_AVR_MCU STREQUAL "atmega328p")
    foreach (scenario abi_access abi_dynamic_cast abi_typeid)
        etl_add_etlstd_sim_test(${scenario} full ${harness_main})
    endforeach()
    # basic_string (test/libstd/string_target*.cpp): what throws nothing, then, with exceptions, its failures
    etl_add_etlstd_sim_test(string_target full ${harness_main})
    if (exceptions_usable)
        foreach (scenario abi_catch abi_catch_member abi_catch_pointer abi_exception_ptr string_target_failures)
            etl_add_etlstd_sim_test(${scenario} full ${harness_main})
        endforeach()
        etl_add_etlstd_sim_test(uncaught full)
        etl_add_etlstd_sim_test(noexcept_violation full)
        etl_add_etlstd_sim_test(terminate_cases full)
    endif()
endif()
if (ETL_AVR_MCU STREQUAL "atmega328p")
    etl_add_etlstd_sim_test(exception_rtti full ${harness_main})
    # Built and linked, not run, with a toolchain whose exceptions do not work (#188)
    if (TEST etlstd-sim-exception_rtti-full AND NOT exceptions_usable)
        set_tests_properties(etlstd-sim-exception_rtti-full PROPERTIES DISABLED TRUE)
    endif()
endif()
