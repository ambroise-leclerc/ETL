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
# Throwing std::bad_alloc needs the C++ ABI of libsupc++, which only some toolchains ship. Without it,
# an allocation failure of the full profile calls std::terminate.
execute_process(COMMAND "${CMAKE_CXX_COMPILER}" "-mmcu=${ETL_AVR_MCU}" -print-file-name=libsupc++.a
                OUTPUT_VARIABLE ETLSTD_LIBSUPCXX OUTPUT_STRIP_TRAILING_WHITESPACE)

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

foreach(ETL_PROFILE minimal full)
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
    add_library(etlstd_${ETL_PROFILE} STATIC ${config_dir}/profile.cpp ${ETLSTD_RUNTIME_SOURCES})
    target_compile_options(etlstd_${ETL_PROFILE} PRIVATE -Os -ffunction-sections -fdata-sections -Wno-literal-suffix)
    if (ETL_PROFILE STREQUAL "full")
        if (IS_ABSOLUTE "${ETLSTD_LIBSUPCXX}")
            target_link_libraries(etlstd_full INTERFACE supc++)
        else()
            target_compile_definitions(etlstd_full PRIVATE ETLSTD_NO_THROWING_NEW)
        endif()
    endif()
    add_library(ETL::${export_name} ALIAS etlstd_${ETL_PROFILE})
    set_target_properties(etlstd_${ETL_PROFILE} PROPERTIES
        EXPORT_NAME ${export_name} OUTPUT_NAME etlstd_${ETL_PROFILE})
    target_link_libraries(etlstd_${ETL_PROFILE} PUBLIC etlstd_headers etlstd_platform_avr)
    target_include_directories(etlstd_${ETL_PROFILE} SYSTEM BEFORE PUBLIC
        $<BUILD_INTERFACE:${config_dir}>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/ETLStd/${ETL_PROFILE}>)
    target_compile_options(etlstd_${ETL_PROFILE} PUBLIC
        "$<$<COMPILE_LANGUAGE:CXX>:${ETLSTD_CXX_STANDARD_OPTION};-ffreestanding;${profile_flags};-nostdinc++>"
        "$<$<COMPILE_LANGUAGE:CXX>:SHELL:-include __etl/config>")
    target_link_options(etlstd_${ETL_PROFILE} INTERFACE -nostdlib++
        "$<BUILD_INTERFACE:LINKER:-T,${CMAKE_CURRENT_LIST_DIR}/etlstd/profile.ld>"
        "$<INSTALL_INTERFACE:LINKER:-T,$<INSTALL_PREFIX>/${CMAKE_INSTALL_LIBDIR}/ETLStd/profile.ld>")
    set_property(TARGET etlstd_${ETL_PROFILE} APPEND PROPERTY INTERFACE_LINK_DEPENDS
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/etlstd/profile.ld>"
        "$<INSTALL_INTERFACE:$<INSTALL_PREFIX>/${CMAKE_INSTALL_LIBDIR}/ETLStd/profile.ld>")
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
install(FILES ${PROJECT_BINARY_DIR}/ETLStdValidate.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/ETLStd COMPONENT ETLStd)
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
export(TARGETS etlstd_headers etlstd_platform_avr etlstd_minimal etlstd_full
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
            --build ${PROJECT_BINARY_DIR} --compiler ${CMAKE_CXX_COMPILER} --mcu ${ETL_AVR_MCU})
    add_test(NAME etlstd-runtime-symbols
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/test_etlstd_runtime.py
            --build ${PROJECT_BINARY_DIR} --compiler ${CMAKE_CXX_COMPILER} --nm ${CMAKE_NM}
            --mcu ${ETL_AVR_MCU} --standard=${ETLSTD_CXX_STANDARD_OPTION})
    add_test(NAME etlstd-platform-symbols
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/check_etlstd_platform_abi.py
            --nm ${CMAKE_NM} --archive $<TARGET_FILE:etlstd_platform_avr>)
endif()
