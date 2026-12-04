/// @file __etl/sleep.h
/// @brief this_thread::sleep_for on the platform clock hooks.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

#include <etlstd/platform.h>

#include "steady_clock.h"

namespace std {

namespace __etl {
inline void sleep_ticks(uint32_t ticks) noexcept {
    if (!etlstd_sleep_ticks(ticks))
        std::terminate(); // returning would be waking up early
}
/// A count of any size, in as many calls of the hook as it takes
inline void sleep_all(uintmax_t ticks) noexcept {
    while (ticks != 0) {
        const uint32_t step = ticks > 0xffffffffUL ? 0xffffffffUL : static_cast<uint32_t>(ticks);
        std::__etl::sleep_ticks(step);
        ticks -= step;
    }
}
} // namespace __etl

namespace this_thread {

/// Waits at least d, rounded up to whole ticks of the platform clock; returns at once when d is not positive.
/// The interrupt state is the business of etlstd_sleep_ticks, which has to restore it.
template <typename Rep, typename Period> void sleep_for(const chrono::duration<Rep, Period> &d) {
    if (!(d > chrono::duration<Rep, Period>::zero()))
        return;
    std::__etl::check_clock();
    using PerUnit = ratio_multiply<typename Period::type, ratio<std::__etl::clock_frequency>>;
    if constexpr (chrono::treat_as_floating_point_v<Rep>) {
        long double ticks = static_cast<long double>(d.count()) * static_cast<long double>(PerUnit::num) /
                            static_cast<long double>(PerUnit::den);
        ticks += ticks * 4 * numeric_limits<long double>::epsilon(); // never below the exact value
        // Counted down as an integer: a floating-point remainder large enough would not change when a chunk is subtracted
        constexpr long double limit = 18446744073709551616.0L; // 2^64, saturated as the integer durations are
        if (ticks >= limit) {
            std::__etl::sleep_all(static_cast<uintmax_t>(-1));
        } else {
            uintmax_t whole = static_cast<uintmax_t>(ticks);
            if (static_cast<long double>(whole) < ticks)
                ++whole;
            std::__etl::sleep_all(whole);
        }
    } else {
        constexpr uintmax_t num = static_cast<uintmax_t>(PerUnit::num);
        constexpr uintmax_t den = static_cast<uintmax_t>(PerUnit::den);
        constexpr uintmax_t largest = static_cast<uintmax_t>(-1);
        static_assert(den - 1 <= largest / num, "the period of the duration cannot be converted to clock ticks");
        uintmax_t whole = static_cast<uintmax_t>(d.count());
        uintmax_t tail = 0;
        if constexpr (den != 1) {
            const uintmax_t part = (whole % den) * num;
            tail = part / den + (part % den != 0 ? 1 : 0);
            whole /= den;
        }
        uintmax_t ticks = whole > (largest - tail) / num ? largest : whole * num + tail;
        std::__etl::sleep_all(ticks);
    }
}

} // namespace this_thread
} // namespace std
