/// @file libstd/src/platform/allocation.cpp
/// @brief Default allocation hooks, on the C library heap

#include <etlstd/platform.h>

#include <stdint.h>
#include <stdlib.h>

// malloc() is aligned for every fundamental type. Beyond that, the block returned by malloc() is
// stored just before the aligned address handed out.
extern "C" [[gnu::weak]] void* etlstd_allocate(size_t size, size_t alignment) noexcept {
    if (alignment == 0 || (alignment & (alignment - 1)) != 0) {
        return nullptr;
    }
    if (alignment <= alignof(max_align_t)) {
        return ::malloc(size);
    }
    const size_t extra = alignment - 1 + sizeof(void*);
    if (size > SIZE_MAX - extra) {
        return nullptr;
    }
    void* const block = ::malloc(size + extra);
    if (block == nullptr) {
        return nullptr;
    }
    const auto address = (reinterpret_cast<uintptr_t>(block) + extra) & ~static_cast<uintptr_t>(alignment - 1);
    auto* const aligned = reinterpret_cast<void*>(address);
    __builtin_memcpy(static_cast<char*>(aligned) - sizeof(void*), &block, sizeof(void*));
    return aligned;
}

extern "C" [[gnu::weak]] void etlstd_deallocate(void* ptr, size_t alignment) noexcept {
    if (ptr != nullptr && alignment > alignof(max_align_t)) {
        __builtin_memcpy(&ptr, static_cast<char*>(ptr) - sizeof(void*), sizeof(void*));
    }
    ::free(ptr);
}
