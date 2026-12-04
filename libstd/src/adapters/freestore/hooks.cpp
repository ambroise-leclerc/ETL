/// @file libstd/src/adapters/freestore/hooks.cpp
/// @brief Strong platform hooks forwarding to etl::FreeStore, and to the clock of the device when it has one

#include "backend.h"

#include <etlstd/platform.h>

using etlstd_adapter::Heap;

extern "C" void* etlstd_allocate(size_t size, size_t alignment) noexcept {
    // The free store does not over-align: failing lets the runtime apply the failure policy of the profile
    if (alignment == 0 || alignment > alignof(max_align_t)) {
        return nullptr;
    }
    char top;
    // Allocate() checks nothing by itself
    return Heap::CanAllocate(size, etlstd_adapter::heapLimit(&top)) ? Heap::Allocate(size) : nullptr;
}

extern "C" void etlstd_deallocate(void* ptr, size_t) noexcept {
    if (ptr != nullptr) {
        Heap::Deallocate(ptr);
    }
}

#ifdef ETLSTD_ADAPTER_HAS_CLOCK
// The three hooks go together: a frequency without a ticking counter would freeze the callers' deadlines
using etlstd_adapter::Device;

extern "C" uint32_t etlstd_ticks_per_second() noexcept { return Device::TicksPerSecond; }
extern "C" uint32_t etlstd_ticks() noexcept { return Device::ticks(); }

extern "C" bool etlstd_sleep_ticks(uint32_t ticks) noexcept {
    Device::sleepTicks(ticks);
    return true;
}
#endif
