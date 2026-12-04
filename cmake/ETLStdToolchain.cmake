# Locates the GCC runtime archives of the toolchain. -nostdlib++ removes libstdc++ only: ETLStd names the
# libraries it needs, and the full profile adds the libsupc++ of the same toolchain.
function(etlstd_find_gcc_runtime library output)
    execute_process(COMMAND "${CMAKE_CXX_COMPILER}" "-mmcu=${ETL_AVR_MCU}" "-print-file-name=${library}"
                    RESULT_VARIABLE result OUTPUT_VARIABLE path OUTPUT_STRIP_TRAILING_WHITESPACE)
    # An unknown file is echoed back as given
    if (NOT result EQUAL 0 OR NOT IS_ABSOLUTE "${path}" OR NOT EXISTS "${path}")
        set(${output} "" PARENT_SCOPE)
        return()
    endif()
    get_filename_component(path "${path}" REALPATH)
    set(${output} "${path}" PARENT_SCOPE)
endfunction()
