/// @file libstd/src/adapters/freestore/hooks.cpp
/// @brief Strong platform hooks forwarding to etl::FreeStore and to the ETL device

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

#ifdef ETLSTD_ADAPTER_HAS_DEVICE
// The ETL device can wait, but counts no time: etlstd_ticks() keeps its default. A tick is one millisecond.
extern "C" uint32_t etlstd_ticks_per_second() noexcept { return 1000; }

extern "C" bool etlstd_sleep_ticks(uint32_t ticks) noexcept {
    for (; ticks != 0; --ticks) {
        // delayTicks() counts CPU cycles and needs a constant
        etlstd_adapter::Device::delayTicks(etlstd_adapter::Device::McuFrequency / 1000);
    }
    return true;
}
#endif
