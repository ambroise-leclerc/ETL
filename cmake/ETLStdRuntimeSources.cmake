# Sources of the ETLStd runtime, one object per replaceable function. The platform hooks come
# from ETLSTD_PLATFORM_SOURCES, or from another allocation backend with ETLSTD_PLATFORM_COMMON_SOURCES.
set(ETLSTD_RUNTIME_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/atexit.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/bad_alloc.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/contracts.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/debugging.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_array.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_array_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_array_nothrow.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_array_nothrow_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_array_sized.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_array_sized_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_nothrow.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_nothrow_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_scalar.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_sized.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/delete_sized_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/exception.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/exception_ptr.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/nested_exception.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/new_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/new_array.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/new_array_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/new_array_nothrow.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/new_array_nothrow_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/new_handler.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/new_nothrow.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/new_nothrow_aligned.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/new_scalar.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/quick_exit.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/stdexcept.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/terminate.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/typeinfo.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/underscore_exit.cpp
)
# The C++ ABI of the AVR runtime, apart from the sources above: the host has its own
set(ETLSTD_ABI_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/deleted_virtual.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/guard.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/pure_virtual.cpp)
# RTTI and dynamic_cast
set(ETLSTD_RTTI_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/bad_cast.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/bad_typeid.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/dynamic_cast.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/fundamental_type_info.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/type_info.cpp)
# Exceptions
set(ETLSTD_EXCEPTION_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/bad_array_new_length.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/catch.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/catch_match.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/exception_allocation.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/exception_globals.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/exception_ptr.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/personality.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/abi/throw.cpp)
# Default platform hooks. The allocation backend is apart: it is the one users of the lists replace.
set(ETLSTD_PLATFORM_COMMON_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/platform/critical.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/platform/panic.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/platform/time.cpp)
set(ETLSTD_PLATFORM_SOURCES ${ETLSTD_PLATFORM_COMMON_SOURCES}
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/platform/allocation.cpp)
