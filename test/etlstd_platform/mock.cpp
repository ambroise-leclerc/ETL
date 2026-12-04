/// @brief The runtime reaches the platform through the hooks, here replaced by the host mock
#include "../libstd_harness/harness.h"
#include "mock_platform.h"

#include <exception>
#include <initializer_list>
#include <new>
#include <stdlib.h>

using mock_platform::state;

namespace {
struct alignas(32) Aligned {
    char data[32];
};
} // namespace

TEST_CASE("allocation reaches the backend, with its alignment") {
    int* volatile value = new int(1);
    CHECK_EQ(state.lastSize, sizeof(int));
    delete value;
    Aligned* volatile aligned = new Aligned;
    CHECK_EQ(state.lastAlignment, 32u);
    delete aligned;
    CHECK_EQ(state.lastAlignment, 32u);
    CHECK_EQ(state.allocations, 2u);
    CHECK_EQ(state.deallocations, 2u);
}

// NOLINTBEGIN(clang-analyzer-cplusplus.NewDeleteLeaks): this allocation fails
TEST_CASE("injected allocation failure") {
    state.failAllocation = true;
    CHECK(::operator new(4, std::nothrow) == nullptr);
    state.failAllocation = false;
}
// NOLINTEND(clang-analyzer-cplusplus.NewDeleteLeaks)

TEST_CASE("injected time") {
    CHECK_EQ(etlstd_ticks_per_second(), 0u);
    CHECK(!etlstd_sleep_ticks(5));
    state.ticksPerSecond = 1000;
    state.ticks = 40;
    CHECK(etlstd_sleep_ticks(2));
    CHECK_EQ(etlstd_ticks(), 42u);
}

TEST_CASE("nested critical sections restore the interrupt state") {
    for (const bool enabled : {true, false}) {
        state.interruptsEnabled = enabled;
        const auto outer = etlstd_critical_enter();
        const auto inner = etlstd_critical_enter();
        etlstd_critical_leave(inner);
        CHECK(!state.interruptsEnabled);
        etlstd_critical_leave(outer);
        CHECK_EQ(state.interruptsEnabled, enabled);
    }
}

// Runs last: ends the program in the panic hook
TEST_CASE("std::terminate panics with its reason") {
    state.onPanic = [] {
        ::_Exit(etl_harness::failures == 0 && state.lastReason == ETLSTD_PANIC_TERMINATE ? 0 : 1);
    };
    std::terminate();
}
