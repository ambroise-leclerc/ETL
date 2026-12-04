# Flash, verify and production-image targets for AVR executables (see docs/programming.md).
#
#   include(cmake/AVRProgramming.cmake)
#   etl_avr_add_programming_targets(<executable target>)
#
# adds <target>-flash, <target>-verify and <target>-production. None of them is built by default,
# and none writes fuses or lock bits.
#
# <target>-flash can erase the EEPROM: on ISP parts avrdude first erases the chip, which keeps the
# EEPROM only when the EESAVE fuse is programmed. See docs/programming.md.

set(ETL_AVR_AVRDUDE "avrdude" CACHE STRING "avrdude executable")
set(ETL_AVR_PROGRAMMER "" CACHE STRING "avrdude programmer id (-c), e.g. usbasp, atmelice_isp, serialupdi")
set(ETL_AVR_PORT "" CACHE STRING "Programmer port (-P); empty to let the tool choose")
set(ETL_AVR_AVRDUDE_FLAGS "" CACHE STRING "Additional avrdude arguments, as a ;-list")
set(ETL_AVR_FLASH_COMMAND "" CACHE STRING
    "Replaces the avrdude flash command (;-list; @ELF@, @HEX@ and @MCU@ are substituted)")
set(ETL_AVR_VERIFY_COMMAND "" CACHE STRING
    "Replaces the avrdude verify command (;-list; @ELF@, @HEX@ and @MCU@ are substituted)")

# Command of the <action> (flash or verify) target of <target>, in <result>
function(_etl_avr_programming_command result action target mcu)
    set(elf "$<TARGET_FILE:${target}>")
    set(hex "${CMAKE_CURRENT_BINARY_DIR}/${target}.flash.hex")
    string(TOUPPER "${action}" upper)
    if (ETL_AVR_${upper}_COMMAND)
        set(command "${ETL_AVR_${upper}_COMMAND}")
        string(REPLACE "@ELF@" "${elf}" command "${command}")
        string(REPLACE "@HEX@" "${hex}" command "${command}")
        string(REPLACE "@MCU@" "${mcu}" command "${command}")
    elseif (ETL_AVR_PROGRAMMER STREQUAL "")
        set(command ${CMAKE_COMMAND} -E echo "Set ETL_AVR_PROGRAMMER (or ETL_AVR_${upper}_COMMAND) to ${action} ${target}"
            COMMAND ${CMAKE_COMMAND} -E false)
    else()
        set(command "${ETL_AVR_AVRDUDE}" -c "${ETL_AVR_PROGRAMMER}" -p "${mcu}")
        if (NOT ETL_AVR_PORT STREQUAL "")
            list(APPEND command -P "${ETL_AVR_PORT}")
        endif()
        list(APPEND command ${ETL_AVR_AVRDUDE_FLAGS})
        if (action STREQUAL "flash")
            list(APPEND command -U "flash:w:${hex}:i")  # avrdude verifies what it writes
        else()
            list(APPEND command -U "flash:v:${hex}:i")
        endif()
    endif()
    set(${result} "${command}" PARENT_SCOPE)
endfunction()

function(etl_avr_add_programming_targets target)
    if (NOT CMAKE_OBJCOPY)
        message(FATAL_ERROR "etl_avr_add_programming_targets needs avr-objcopy (CMAKE_OBJCOPY)")
    endif()
    # The toolchain file sets -mmcu at the first configuration only: changing ETL_AVR_MCU afterwards
    # would send an image built for one device to another
    if (CMAKE_CXX_FLAGS MATCHES "-mmcu=([A-Za-z0-9]+)" AND NOT CMAKE_MATCH_1 STREQUAL ETL_AVR_MCU)
        message(FATAL_ERROR "ETL_AVR_MCU is ${ETL_AVR_MCU} but this build directory compiles for ${CMAKE_MATCH_1}. "
                            "Configure a new build directory to change the device.")
    endif()
    set(prefix "${CMAKE_CURRENT_BINARY_DIR}/${target}")
    set(elf "$<TARGET_FILE:${target}>")

    # One Intel HEX file per memory. The fuse, lock and signature sections of the ELF are linked at
    # addresses above 0x810000: they must not end up in the flash image.
    set(images
        COMMAND ${CMAKE_OBJCOPY} -O ihex -R .eeprom -R .fuse -R .lock -R .signature -R .user_signatures
                ${elf} ${prefix}.flash.hex)
    # A memory the program does not define gives a file with the end-of-file record only
    foreach(memory eeprom fuse lock)
        list(APPEND images
             COMMAND ${CMAKE_OBJCOPY} -O ihex -j .${memory} --set-section-flags .${memory}=alloc,load
                     --change-section-lma .${memory}=0 --no-change-warnings ${elf} ${prefix}.${memory}.hex)
    endforeach()
    add_custom_target(${target}-production ${images}
        BYPRODUCTS ${prefix}.flash.hex ${prefix}.eeprom.hex ${prefix}.fuse.hex ${prefix}.lock.hex
        COMMENT "Production images of ${target}: flash, eeprom, fuse, lock"
        VERBATIM)
    add_dependencies(${target}-production ${target})

    foreach(action flash verify)
        _etl_avr_programming_command(command ${action} ${target} "${ETL_AVR_MCU}")
        add_custom_target(${target}-${action} COMMAND ${command} USES_TERMINAL VERBATIM)
        add_dependencies(${target}-${action} ${target}-production)
    endforeach()
endfunction()
