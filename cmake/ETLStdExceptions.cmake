# The default linker script leaves the exception tables in a flash section of their own, while the personality routine
# reads them from data memory: writes a copy of the default script which places them in .data.
# The copy also serves the other devices of an installed package: the default script depends on the architecture only,
# that of the multilib, and holds no memory size of a device. The compiler driver gives the data address on the command
# line.
function(etlstd_write_exception_linker_script path)
    execute_process(COMMAND "${CMAKE_CXX_COMPILER}" "-mmcu=${ETL_AVR_MCU}" -nostartfiles -nostdlib -Wl,--verbose
                            -o "${CMAKE_CURRENT_BINARY_DIR}/etlstd_script_probe.elf"
                    OUTPUT_VARIABLE linker_output ERROR_QUIET)
    string(REGEX REPLACE "^.*\n=+\n(.*)\n=+\n.*$" "\\1" linker_script "${linker_output}")
    set(data_end "_edata = . ;")
    string(FIND "${linker_script}" "${data_end}" data_end_position)
    if (linker_script STREQUAL linker_output OR data_end_position EQUAL -1)
        message(FATAL_ERROR "ETLStd cannot derive the exception linker script from the default one.")
    endif()
    string(REPLACE "${data_end}" "*(.gcc_except_table .gcc_except_table.*)\n    ${data_end}" linker_script
           "${linker_script}")
    file(WRITE "${path}" "${linker_script}\n")
endfunction()
