/// @file libstd/src/abi/exception_allocation.cpp
/// @brief Storage of the exception objects (Itanium C++ ABI 2.4.2)
// The storage comes from the allocation hook of the platform. A reserve takes the small exceptions, std::bad_alloc
// first, when it fails.

#include "exception.h"

#include <etlstd/platform.h>

namespace {

using __etl::abi::ExceptionHeader;

constexpr size_t reserved_object = 8; // the standard exceptions without a nested one fit
struct Slot {
    bool used;
    unsigned char bytes[sizeof(ExceptionHeader) + reserved_object];
};
Slot reserve[2];

} // namespace

namespace __cxxabiv1 {

extern "C" void *__cxa_allocate_exception(size_t size) noexcept {
    void *memory = etlstd_allocate(sizeof(ExceptionHeader) + size, alignof(max_align_t));
    if (memory == nullptr && size <= reserved_object) {
        for (Slot &slot : reserve) {
            if (!slot.used) {
                slot.used = true;
                memory = slot.bytes;
                break;
            }
        }
    }
    if (memory == nullptr) {
        std::terminate();
    }
    __builtin_memset(memory, 0, sizeof(ExceptionHeader));
    return static_cast<ExceptionHeader *>(memory) + 1;
}

extern "C" void __cxa_free_exception(void *object) noexcept {
    void *const memory = &__etl::abi::header_of_object(object);
    for (Slot &slot : reserve) {
        if (memory == slot.bytes) {
            slot.used = false;
            return;
        }
    }
    etlstd_deallocate(memory, alignof(max_align_t));
}

} // namespace __cxxabiv1
