// A mock of the platform clock hooks (include/etlstd/platform.h): the tick count only moves when told to.
// To be included in exactly one translation unit of a program.
#pragma once

#include <etlstd/platform.h>

namespace mock_clock {
inline uint32_t now = 0;
inline uint32_t frequency = ETLSTD_CLOCK_FREQUENCY;
inline unsigned sleeps = 0;
inline unsigned long long slept = 0;

inline void reset() {
    now = 0;
    sleeps = 0;
    slept = 0;
}
} // namespace mock_clock

extern "C" uint32_t etlstd_ticks_per_second() noexcept { return mock_clock::frequency; }
extern "C" uint32_t etlstd_ticks() noexcept { return mock_clock::now; }
extern "C" bool etlstd_sleep_ticks(uint32_t ticks) noexcept {
    ++mock_clock::sleeps;
    mock_clock::slept += ticks;
    mock_clock::now += ticks;
    return true;
}
