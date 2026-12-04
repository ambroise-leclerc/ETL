/// @file libstd/src/adapters/freestore/backend.h
/// @brief What the adapter forwards to: etl::FreeStore, and the ETL device when F_CPU gives it a frequency.
/// The host test substitutes fakes with its own backend.h.
#pragma once

// freestore.h expects the C headers to come first
#include <stdint.h>
#include <stdlib.h>

#include <etl/debug_policies.h>
#include <etl/freestore.h>

#ifdef F_CPU
#include <etl/ioports.h>
#define ETLSTD_ADAPTER_HAS_DEVICE 1
#endif

namespace etlstd_adapter {

using Heap = etl::FreeStore;
#ifdef ETLSTD_ADAPTER_HAS_DEVICE
using Device = etl::Device;
#endif

/// First address the free store must not reach: as for avr-libc malloc()
inline const void* heapLimit(const char* stackTop) {
    return __malloc_heap_end != nullptr ? __malloc_heap_end : stackTop - __malloc_margin;
}

} // namespace etlstd_adapter
