#include "mock_platform.h"

#include <stdlib.h>

using mock_platform::state;

extern "C" void* etlstd_allocate(size_t size, size_t alignment) noexcept {
    state.lastSize = size;
    state.lastAlignment = alignment;
    if (state.failAllocation) {
        return nullptr;
    }
    ++state.allocations;
    return ::aligned_alloc(alignment, (size + alignment - 1) / alignment * alignment);
}

extern "C" void etlstd_deallocate(void* ptr, size_t alignment) noexcept {
    if (ptr != nullptr) {
        ++state.deallocations;
        state.lastAlignment = alignment;
    }
    ::free(ptr);
}

extern "C" void etlstd_panic(etlstd_panic_reason_t reason) noexcept {
    ++state.panics;
    state.lastReason = reason;
    if (state.onPanic != nullptr) {
        state.onPanic();
    }
    ::abort();
}

extern "C" uint32_t etlstd_ticks_per_second() noexcept { return state.ticksPerSecond; }
extern "C" uint32_t etlstd_ticks() noexcept { return state.ticksPerSecond != 0 ? state.ticks : 0; }

extern "C" bool etlstd_sleep_ticks(uint32_t ticks) noexcept {
    if (state.ticksPerSecond == 0) {
        return false;
    }
    state.slept += ticks;
    state.ticks += ticks;
    return true;
}

extern "C" etlstd_irq_state_t etlstd_critical_enter() noexcept {
    const etlstd_irq_state_t previous = state.interruptsEnabled ? 0x80 : 0;
    state.interruptsEnabled = false;
    return previous;
}

extern "C" void etlstd_critical_leave(etlstd_irq_state_t previous) noexcept {
    state.interruptsEnabled = (previous & 0x80) != 0;
}
