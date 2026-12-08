# Sources of the ETLStd runtime, one object per replaceable function. The platform hooks come
# from ETLSTD_PLATFORM_SOURCES, or from another allocation backend with ETLSTD_PLATFORM_COMMON_SOURCES.
set(ETLSTD_RUNTIME_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/runtime/abort.cpp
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
# Default platform hooks. The allocation backend is apart: it is the one users of the lists replace.
set(ETLSTD_PLATFORM_COMMON_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/platform/critical.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/platform/panic.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/platform/time.cpp)
set(ETLSTD_PLATFORM_SOURCES ${ETLSTD_PLATFORM_COMMON_SOURCES}
    ${CMAKE_CURRENT_LIST_DIR}/../libstd/src/platform/allocation.cpp)
