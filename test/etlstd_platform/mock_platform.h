#pragma once

#include <etlstd/platform.h>

/// Host backend of the platform ABI: records the calls, and lets a test choose what the platform answers
namespace mock_platform {

struct State {
    unsigned allocations = 0, deallocations = 0;
    size_t lastSize = 0, lastAlignment = 0;
    bool failAllocation = false;
    uint32_t ticksPerSecond = 0, ticks = 0, slept = 0;
    bool interruptsEnabled = true;
    unsigned panics = 0;
    etlstd_panic_reason_t lastReason = ETLSTD_PANIC_UNSPECIFIED;
    void (*onPanic)() = nullptr;  // must end the program
};

inline State state;

} // namespace mock_platform
