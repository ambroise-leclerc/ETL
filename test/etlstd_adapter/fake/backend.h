// Fake free store and device for the host test of the adapter
#pragma once

#include <stddef.h>
#include <stdint.h>

#define ETLSTD_ADAPTER_HAS_CLOCK 1

namespace etlstd_adapter {

struct Heap {
    static inline unsigned allocations = 0, deallocations = 0;
    static inline size_t lastSize = 0;
    static inline void* lastFreed = nullptr;
    static inline bool full = false;
    static inline unsigned char storage[128];

    static bool CanAllocate(size_t size, const void*) noexcept { return !full && size <= sizeof(storage); }
    static void* Allocate(size_t size) noexcept {
        ++allocations;
        lastSize = size;
        return storage;
    }
    static void Deallocate(void* ptr) noexcept {
        ++deallocations;
        lastFreed = ptr;
    }
};

struct Device {
    static constexpr uint32_t TicksPerSecond = 500;
    static inline uint32_t now = 0, slept = 0;
    static uint32_t ticks() { return now; }
    static void sleepTicks(uint32_t count) {
        slept += count;
        now += count;
    }
};

inline size_t blockSize(const void*) { return Heap::lastSize; }
inline const void* heapLimit(const char*) { return nullptr; }

} // namespace etlstd_adapter
