/// @file delay.h
/// @brief Fixed busy-wait delays in cycles of the device, for the drivers.
//
// Embedded Template Library
// Copyright (c) 2014-2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include <etl/ioports.h>

#include <stdint.h>

namespace etl {

/// Waits at least Microseconds, rounded up to whole cycles. Interrupts lengthen the delay.
template <uint32_t Microseconds> [[gnu::always_inline]] inline void delayMicroseconds() {
    constexpr uint64_t cycles = (static_cast<uint64_t>(Microseconds) * Device::McuFrequency + 999999U) / 1000000U;
    static_assert(cycles <= UINT32_MAX, "the delay is too long");
    Device::delayTicks(static_cast<uint32_t>(cycles));
}

} // namespace etl
