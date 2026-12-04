/// @file delay.h
/// @brief Fixed busy-wait delays in cycles of the device, for the drivers.
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include <stdint.h>

// A host build without the Mock device of the test suite has no device: its drivers only get the public include paths
#if defined(__AVR__) || defined(__ESP_ESP8266__) || defined(__ESP_ESP07__) || __has_include(<MockDevice.h>)
#define ETL_DELAY_HAS_DEVICE 1
#include <etl/ioports.h>
#else
#define ETL_DELAY_HAS_DEVICE 0
#include <chrono>
#include <thread>
#endif

namespace etl {

/// Waits at least Microseconds, rounded up to whole cycles. Interrupts lengthen the delay. On a host without a
/// device, the thread sleeps instead.
template <uint32_t Microseconds> [[gnu::always_inline]] inline void delayMicroseconds() {
#if ETL_DELAY_HAS_DEVICE
    constexpr uint64_t cycles = (static_cast<uint64_t>(Microseconds) * Device::McuFrequency + 999999U) / 1000000U;
    static_assert(cycles <= UINT32_MAX, "the delay is too long");
    Device::delayTicks(static_cast<uint32_t>(cycles));
#else
    std::this_thread::sleep_for(std::chrono::microseconds(Microseconds));
#endif
}

} // namespace etl

#undef ETL_DELAY_HAS_DEVICE
