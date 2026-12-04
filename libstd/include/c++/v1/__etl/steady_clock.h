/// @file __etl/steady_clock.h
/// @brief chrono::steady_clock, declared only when the program configures the platform clock.
//
// Embedded Template Library
// Copyright (c) 2026, Ambroise Leclerc
//   All rights reserved. BSD license, see the LICENSE file of the repository.
#pragma once

// ETLSTD_CLOCK_FREQUENCY, the ticks per second of the platform clock hooks (include/etlstd/platform.h), has to be
// the same in every translation unit. Without it the clock and this_thread::sleep_for are not declared.
#if defined(ETLSTD_CLOCK_FREQUENCY)

#include <etlstd/platform.h>

#include "../exception"
#include "duration.h"

namespace std {

namespace __etl {
static_assert((ETLSTD_CLOCK_FREQUENCY) > 0 && (ETLSTD_CLOCK_FREQUENCY) <= 0xffffffffULL,
              "ETLSTD_CLOCK_FREQUENCY must be a positive number of ticks per second");
inline constexpr uint32_t clock_frequency = static_cast<uint32_t>(ETLSTD_CLOCK_FREQUENCY);

// A platform which does not run the configured clock cannot keep the time contract
inline void check_clock() noexcept {
    if (etlstd_ticks_per_second() != clock_frequency)
        std::terminate();
}
} // namespace __etl

namespace chrono {

/// The 32-bit platform tick count, extended in software. now() has to be called at least once in every period of
/// 2^32 ticks, otherwise whole periods are not counted; the clock never goes backwards.
class steady_clock {
public:
    using rep = long long;
    using period = ratio<1, std::__etl::clock_frequency>;
    using duration = chrono::duration<rep, period>;
    using time_point = chrono::time_point<steady_clock>;
    static constexpr bool is_steady = true;

    static time_point now() noexcept {
        std::__etl::check_clock();
        const etlstd_irq_state_t state = etlstd_critical_enter();
        const uint32_t ticks = etlstd_ticks();
        if (ticks < last_)
            ++wraps_;
        last_ = ticks;
        const unsigned long long total = (static_cast<unsigned long long>(wraps_) << 32) | ticks;
        etlstd_critical_leave(state);
        return time_point(duration(static_cast<rep>(total)));
    }

private:
    inline static uint32_t last_ = 0;
    inline static uint32_t wraps_ = 0;
};

} // namespace chrono
} // namespace std

#endif
