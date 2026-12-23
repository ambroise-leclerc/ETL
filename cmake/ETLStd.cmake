include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(CheckCXXCompilerFlag)

if (NOT CMAKE_SYSTEM_PROCESSOR STREQUAL "avr" OR NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    message(FATAL_ERROR "ETLStd requires AVR GCC; configure with cmake/avr-gcc-toolchain.cmake.")
endif()
if (CMAKE_CXX_COMPILER_VERSION VERSION_LESS 14.2)
    message(FATAL_ERROR "ETLStd requires AVR GCC 14.2 or newer for C++23 and -nostdlib++.")
endif()
if (NOT DEFINED ETL_AVR_MCU OR ETL_AVR_MCU STREQUAL "")
    message(FATAL_ERROR "ETLStd requires a nonempty ETL_AVR_MCU.")
endif()
execute_process(COMMAND "${CMAKE_CXX_COMPILER}" "-mmcu=${ETL_AVR_MCU}" -print-multi-directory
                RESULT_VARIABLE result OUTPUT_VARIABLE ETLSTD_MULTILIB OUTPUT_STRIP_TRAILING_WHITESPACE)
if (NOT result EQUAL 0 OR ETLSTD_MULTILIB STREQUAL "" OR ETLSTD_MULTILIB MATCHES "(^/|\\.\\.)")
    message(FATAL_ERROR "Cannot resolve AVR GCC multilib for ETL_AVR_MCU=${ETL_AVR_MCU}.")
endif()
foreach(flag -ffreestanding -fno-exceptions -fno-rtti -fexceptions -frtti -nostdinc++ -nostdlib++)
    string(MAKE_C_IDENTIFIER "ETLSTD_SUPPORTS_${flag}" check)
    check_cxx_compiler_flag("${flag}" ${check})
    if (NOT ${check})
        message(FATAL_ERROR "ETLStd requires compiler support for ${flag}.")
    endif()
endforeach()

set(ETLSTD_CXX_STANDARD_OPTION "${CMAKE_CXX${ETL_CXX_STANDARD}_STANDARD_COMPILE_OPTION}")
include(${CMAKE_CURRENT_LIST_DIR}/ETLStdRuntimeSources.cmake)
include(${CMAKE_CURRENT_LIST_DIR}/ETLStdToolchain.cmake)
etlstd_find_gcc_runtime(libgcc.a ETLSTD_LIBGCC)
if (ETLSTD_LIBGCC STREQUAL "")
    message(FATAL_ERROR "ETLStd cannot locate libgcc.a for ETL_AVR_MCU=${ETL_AVR_MCU} with ${CMAKE_CXX_COMPILER}.")
endif()
# libgcc.a is installed in lib/gcc/<target>/<version>: another version means a mixed toolchain
string(REPLACE "." "\\." version_pattern "${CMAKE_CXX_COMPILER_VERSION}")
string(REGEX MATCH "^[0-9]+" gcc_major "${CMAKE_CXX_COMPILER_VERSION}")
if (NOT ETLSTD_LIBGCC MATCHES "/(${version_pattern}|${gcc_major})/")
    message(FATAL_ERROR "ETLStd: ${ETLSTD_LIBGCC} does not belong to GCC ${CMAKE_CXX_COMPILER_VERSION}.")
endif()
option(ETL_STD_FULL "Build the full ETLStd profile: exceptions and RTTI" ON)
set(ETLSTD_PROFILES minimal)
if (ETL_STD_FULL)
    list(APPEND ETLSTD_PROFILES full)
endif()
set_property(GLOBAL PROPERTY ETLSTD_PROFILES "${ETLSTD_PROFILES}")
include(${CMAKE_CURRENT_LIST_DIR}/ETLStdExceptions.cmake)
set(ETLSTD_EXCEPTIONS_USABLE FALSE)
if (ETL_STD_FULL)
    etlstd_check_exceptions(ETLSTD_EXCEPTIONS_USABLE)
    if (ETLSTD_EXCEPTIONS_USABLE)
        set(exception_script "${PROJECT_BINARY_DIR}/etlstd/exceptions.ld")
        etlstd_write_exception_linker_script("${exception_script}")
        install(FILES "${exception_script}" DESTINATION ${CMAKE_INSTALL_LIBDIR}/ETLStd/${ETLSTD_MULTILIB}
            COMPONENT ETLStd)
    else()
        message(STATUS "ETLStd: with ${CMAKE_CXX_COMPILER}, a throw terminates the program: exceptions need AVR GCC 15 "
                       "or newer (docs/avr-exceptions.md).")
    endif()
endif()
set_property(GLOBAL PROPERTY ETLSTD_EXCEPTIONS_USABLE "${ETLSTD_EXCEPTIONS_USABLE}")

add_library(etlstd_headers INTERFACE)
set_target_properties(etlstd_headers PROPERTIES EXPORT_NAME StdHeaders)
target_include_directories(etlstd_headers SYSTEM INTERFACE
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/libstd/include/c++/v1>
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/ETLStd/c++/v1>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/ETLStd/vendor>)

# The default platform hooks, shared by both profiles: they depend on neither exceptions nor RTTI
add_library(etlstd_platform_avr STATIC ${ETLSTD_PLATFORM_SOURCES})
add_library(ETL::StdPlatformAvr ALIAS etlstd_platform_avr)
set_target_properties(etlstd_platform_avr PROPERTIES EXPORT_NAME StdPlatformAvr)
target_include_directories(etlstd_platform_avr PRIVATE ${PROJECT_SOURCE_DIR}/include)
target_compile_options(etlstd_platform_avr PRIVATE ${ETLSTD_CXX_STANDARD_OPTION} -ffreestanding -fno-exceptions
    -fno-rtti -Os -ffunction-sections -fdata-sections)
install(TARGETS etlstd_platform_avr EXPORT ETLStdTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/ETLStd/${ETLSTD_MULTILIB} COMPONENT ETLStd)

# abort, apart: the panic hooks call it, and the linker has read the runtime by then. It follows every library of the
# profiles which refers to abort, and precedes the C library, whose abort runs the atexit functions and the static
# destructors.
add_library(etlstd_abort STATIC ${PROJECT_SOURCE_DIR}/libstd/src/runtime/abort.cpp)
set_target_properties(etlstd_abort PROPERTIES EXPORT_NAME StdAbort)
target_compile_options(etlstd_abort PRIVATE ${ETLSTD_CXX_STANDARD_OPTION} -ffreestanding -fno-exceptions -fno-rtti -Os
    -ffunction-sections -fdata-sections)
install(TARGETS etlstd_abort EXPORT ETLStdTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/ETLStd/${ETLSTD_MULTILIB} COMPONENT ETLStd)

# Opt-in adapter: platform hooks and C heap on etl::FreeStore. Linked by no profile. Delivered as sources, built by
# the consumer: etl::FreeStore depends on its definitions (ETL_FREESTORE_LOG_DEPTH), which must be the program's.
set(adapter_dir ${PROJECT_SOURCE_DIR}/libstd/src/adapters/freestore)
set(adapter_install_dir ${CMAKE_INSTALL_DATADIR}/ETLStd/adapters/freestore)
add_library(etlstd_platform_freestore INTERFACE)
add_library(ETL::StdPlatformFreeStore ALIAS etlstd_platform_freestore)
set_target_properties(etlstd_platform_freestore PROPERTIES EXPORT_NAME StdPlatformFreeStore)
target_sources(etlstd_platform_freestore INTERFACE
    $<BUILD_INTERFACE:${adapter_dir}/hooks.cpp>
    $<INSTALL_INTERFACE:${adapter_install_dir}/hooks.cpp>)
target_link_libraries(etlstd_platform_freestore INTERFACE etlstd_headers)
target_link_options(etlstd_platform_freestore INTERFACE
    "LINKER:--wrap=malloc,--wrap=free,--wrap=realloc")
install(TARGETS etlstd_platform_freestore EXPORT ETLStdTargets COMPONENT ETLStd)
install(FILES ${adapter_dir}/hooks.cpp ${adapter_dir}/backend.h DESTINATION ${adapter_install_dir} COMPONENT ETLStd)

foreach(ETL_PROFILE IN LISTS ETLSTD_PROFILES)
    if (ETL_PROFILE STREQUAL "minimal")
        set(export_name StdMinimal)
        set(ETL_PROFILE_EXCEPTIONS 0)
        set(ETL_PROFILE_RTTI 0)
        set(profile_flags -fno-exceptions -fno-rtti)
    else()
        set(export_name StdFull)
        set(ETL_PROFILE_EXCEPTIONS 1)
        set(ETL_PROFILE_RTTI 1)
        set(profile_flags -fexceptions -frtti)
    endif()
    set(config_dir "${PROJECT_BINARY_DIR}/etlstd/${ETL_PROFILE}")
    configure_file(${CMAKE_CURRENT_LIST_DIR}/etlstd/config.in ${config_dir}/__etl/config @ONLY)
    configure_file(${PROJECT_SOURCE_DIR}/libstd/runtime/profile.cpp.in ${config_dir}/profile.cpp @ONLY)
    add_library(etlstd_${ETL_PROFILE} STATIC ${config_dir}/profile.cpp ${ETLSTD_RUNTIME_SOURCES}
        ${ETLSTD_ABI_SOURCES})
    target_compile_options(etlstd_${ETL_PROFILE} PRIVATE -Os -ffunction-sections -fdata-sections -Wno-literal-suffix)
    add_library(ETL::${export_name} ALIAS etlstd_${ETL_PROFILE})
    set_target_properties(etlstd_${ETL_PROFILE} PROPERTIES
        EXPORT_NAME ${export_name} OUTPUT_NAME etlstd_${ETL_PROFILE})
    # The order matters to the static libraries: runtime, hooks, abort, C library, compiler runtime
    target_link_libraries(etlstd_${ETL_PROFILE} PUBLIC etlstd_headers etlstd_platform_avr etlstd_abort c gcc)
    if (ETL_PROFILE STREQUAL "full")
        target_sources(etlstd_full PRIVATE ${ETLSTD_RTTI_SOURCES} ${ETLSTD_EXCEPTION_SOURCES})
    endif()
    target_include_directories(etlstd_${ETL_PROFILE} SYSTEM BEFORE PUBLIC
        $<BUILD_INTERFACE:${config_dir}>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/ETLStd/${ETL_PROFILE}>)
    target_compile_options(etlstd_${ETL_PROFILE} PUBLIC
        "$<$<COMPILE_LANGUAGE:CXX>:${ETLSTD_CXX_STANDARD_OPTION};-ffreestanding;${profile_flags};-nostdinc++>"
        "$<$<COMPILE_LANGUAGE:CXX>:SHELL:-include __etl/config>"
        # The static objects register their destructors on the list of atexit (libstd/src/runtime/atexit.cpp),
        # unless the target sets ETL_STD_NO_CXA_ATEXIT: an option of its own could not follow this one
        "$<$<AND:$<COMPILE_LANGUAGE:CXX>,$<NOT:$<BOOL:$<TARGET_PROPERTY:ETL_STD_NO_CXA_ATEXIT>>>>:-fuse-cxa-atexit>")
    target_link_options(etlstd_${ETL_PROFILE} INTERFACE -nostdlib++
        "$<BUILD_INTERFACE:LINKER:-T,${CMAKE_CURRENT_LIST_DIR}/etlstd/profile.ld>"
        "$<INSTALL_INTERFACE:LINKER:-T,$<INSTALL_PREFIX>/${CMAKE_INSTALL_LIBDIR}/ETLStd/profile.ld>")
    set_property(TARGET etlstd_${ETL_PROFILE} APPEND PROPERTY INTERFACE_LINK_DEPENDS
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/etlstd/profile.ld>"
        "$<INSTALL_INTERFACE:$<INSTALL_PREFIX>/${CMAKE_INSTALL_LIBDIR}/ETLStd/profile.ld>")
    if (ETL_PROFILE STREQUAL "full" AND ETLSTD_EXCEPTIONS_USABLE)
        target_sources(etlstd_full PRIVATE ${PROJECT_SOURCE_DIR}/libstd/src/abi/exception_heap_margin.cpp)
        # The script replaces the default one: a program with its own sets ETL_STD_CUSTOM_LINKER_SCRIPT, and places
        # .gcc_except_table in .data itself. It must follow profile.ld: ld rejects the reverse order.
        set(unless_custom "$<NOT:$<BOOL:$<TARGET_PROPERTY:ETL_STD_CUSTOM_LINKER_SCRIPT>>>")
        set(installed_script "$<INSTALL_PREFIX>/${CMAKE_INSTALL_LIBDIR}/ETLStd/${ETLSTD_MULTILIB}/exceptions.ld")
        target_link_options(etlstd_full INTERFACE "LINKER:--undefined=__etl_exception_heap_margin"
            "$<BUILD_INTERFACE:$<${unless_custom}:-Wl$<COMMA>-T$<COMMA>${exception_script}>>"
            "$<INSTALL_INTERFACE:$<${unless_custom}:-Wl$<COMMA>-T$<COMMA>${installed_script}>>")
    endif()
    install(TARGETS etlstd_${ETL_PROFILE} EXPORT ETLStdTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}/ETLStd/${ETLSTD_MULTILIB} COMPONENT ETLStd)
    install(FILES ${config_dir}/__etl/config
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ETLStd/${ETL_PROFILE}/__etl COMPONENT ETLStd)
endforeach()
install(FILES ${CMAKE_CURRENT_LIST_DIR}/etlstd/profile.ld
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/ETLStd COMPONENT ETLStd)
install(TARGETS etlstd_headers EXPORT ETLStdTargets COMPONENT ETLStd)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/libstd/include/c++/v1/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ETLStd/c++/v1 COMPONENT ETLStd)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ETLStd/vendor COMPONENT ETLStd)
include(${CMAKE_CURRENT_LIST_DIR}/ETLStdValidate.cmake)
configure_file(${CMAKE_CURRENT_LIST_DIR}/ETLStdValidate.cmake
    ${PROJECT_BINARY_DIR}/ETLStdValidate.cmake COPYONLY)
configure_file(${CMAKE_CURRENT_LIST_DIR}/ETLStdExceptions.cmake
    ${PROJECT_BINARY_DIR}/ETLStdExceptions.cmake COPYONLY)
install(FILES ${PROJECT_BINARY_DIR}/ETLStdValidate.cmake ${PROJECT_BINARY_DIR}/ETLStdExceptions.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ETLStd COMPONENT ETLStd)
set(ETLSTD_HAS_FULL FALSE)
if ("full" IN_LIST ETLSTD_PROFILES)
    set(ETLSTD_HAS_FULL TRUE)
endif()
set(package_dir ${CMAKE_INSTALL_LIBDIR}/cmake/ETLStd)
set(ETLSTD_BUILD_TREE TRUE)
configure_package_config_file(${CMAKE_CURRENT_LIST_DIR}/ETLStdConfig.cmake.in
    ${PROJECT_BINARY_DIR}/ETLStdConfig.cmake INSTALL_DESTINATION ${package_dir})
set(ETLSTD_BUILD_TREE FALSE)
configure_package_config_file(${CMAKE_CURRENT_LIST_DIR}/ETLStdConfig.cmake.in
    ${PROJECT_BINARY_DIR}/install/ETLStdConfig.cmake INSTALL_DESTINATION ${package_dir})
# Keep 0.x package compatibility within a minor release.
write_basic_package_version_file(${PROJECT_BINARY_DIR}/ETLStdConfigVersion.cmake
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMinorVersion)
list(TRANSFORM ETLSTD_PROFILES PREPEND etlstd_ OUTPUT_VARIABLE profile_targets)
export(TARGETS etlstd_headers etlstd_platform_avr etlstd_abort etlstd_platform_freestore ${profile_targets}
    NAMESPACE ETL:: FILE ${PROJECT_BINARY_DIR}/ETLStdTargets.cmake)
install(EXPORT ETLStdTargets NAMESPACE ETL:: DESTINATION ${package_dir} COMPONENT ETLStd)
install(FILES ${PROJECT_BINARY_DIR}/install/ETLStdConfig.cmake ${PROJECT_BINARY_DIR}/ETLStdConfigVersion.cmake
    DESTINATION ${package_dir} COMPONENT ETLStd)

if (PROJECT_IS_TOP_LEVEL)
    include(CTest)
endif()
if (PROJECT_IS_TOP_LEVEL AND BUILD_TESTING)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME etlstd-profile-package
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/test_etlstd_profiles.py
            --build ${PROJECT_BINARY_DIR} --compiler ${CMAKE_CXX_COMPILER} --mcu ${ETL_AVR_MCU}
            --profiles ${ETLSTD_PROFILES})
    add_test(NAME etlstd-freestore-adapter
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/test_etlstd_freestore_adapter.py
            --build ${PROJECT_BINARY_DIR} --mcu ${ETL_AVR_MCU} --compiler ${CMAKE_CXX_COMPILER} --nm ${CMAKE_NM})
    add_test(NAME etlstd-abi
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/test_etlstd_abi.py
            --build ${PROJECT_BINARY_DIR} --compiler ${CMAKE_CXX_COMPILER}
            --mcu ${ETL_AVR_MCU} --standard=${ETLSTD_CXX_STANDARD_OPTION} --profiles ${ETLSTD_PROFILES})
    add_test(NAME etlstd-runtime-symbols
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/test_etlstd_runtime.py
            --build ${PROJECT_BINARY_DIR} --compiler ${CMAKE_CXX_COMPILER} --nm ${CMAKE_NM}
            --mcu ${ETL_AVR_MCU} --standard=${ETLSTD_CXX_STANDARD_OPTION} --profiles ${ETLSTD_PROFILES})
    add_test(NAME etlstd-platform-symbols
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/check_etlstd_platform_abi.py
            --nm ${CMAKE_NM} --archive $<TARGET_FILE:etlstd_platform_avr>)
endif()
