/// @file libstd/src/adapters/freestore/backend.h
/// @brief What the adapter forwards to: etl::FreeStore, and the clock of the ETL device when it has one.
/// The host test substitutes fakes with its own backend.h.
#pragma once

// freestore.h expects the C headers to come first
#include <stdint.h>
#include <stdlib.h>

#include <etl/debug_policies.h>
#include <etl/freestore.h>

// The clock hooks need a device providing Device::TicksPerSecond, Device::ticks() and Device::sleepTicks(n):
// a backend.h for such a device defines ETLSTD_ADAPTER_HAS_CLOCK and etlstd_adapter::Device. No ETL device
// counts time today, so the clock stays unavailable.

namespace etlstd_adapter {

using Heap = etl::FreeStore;

/// First address the free store must not reach: as for avr-libc malloc()
inline const void* heapLimit(const char* stackTop) {
    return __malloc_heap_end != nullptr ? __malloc_heap_end : stackTop - __malloc_margin;
}

/// Size of a block returned by Heap::Allocate(): the low bits of the chunk descriptor preceding it
inline size_t blockSize(const void* ptr) { return *(static_cast<const uint16_t*>(ptr) - 1) & 0x1FFF; }

} // namespace etlstd_adapter
