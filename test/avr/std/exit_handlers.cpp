/// @brief The registrations of atexit and at_quick_exit on the target ([support.start.term]): at least 32 functions
/// each, and a function registered by a handler runs next
#include "../../libstd_harness/harness.h"

#include <stdlib.h>

namespace {

constexpr uint8_t registrations = 32; // the minimum which C++ requires
uint8_t calls;
bool nested;

void report() {
    etl_harness::check(calls == registrations - 2, __LINE__);
    etl_harness::check(nested, __LINE__);
    etl_harness::put(static_cast<unsigned long>(etl_harness::checks));
    etl_harness::put(" checks, ");
    etl_harness::put(static_cast<unsigned long>(etl_harness::failures));
    etl_harness::put(" failed");
    etl_harness::endLine();
    etl_harness::put(etl_harness::failures == 0 ? "PASS" : "FAIL");
    etl_harness::endLine();
    cli();
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    sleep_enable();
    for (;;)
        sleep_cpu();
}

void counted() { ++calls; }
void registered_by_a_handler() {
    etl_harness::check(calls == 0, __LINE__); // before the functions registered earlier
    nested = true;
}

} // namespace

#ifdef ETL_TEST_QUICK_EXIT
#define REGISTER at_quick_exit
#define TERMINATE quick_exit
#else
#define REGISTER atexit
#define TERMINATE exit
#endif

namespace {
void registers() { etl_harness::check(REGISTER(registered_by_a_handler) == 0, __LINE__); }
} // namespace

int main() {
    // The first registered runs last: it reports
    etl_harness::check(REGISTER(report) == 0, __LINE__);
    for (uint8_t i = 1; i < registrations - 1; ++i)
        etl_harness::check(REGISTER(counted) == 0, __LINE__);
    etl_harness::check(REGISTER(registers) == 0, __LINE__);
    // 32 registrations so far; the one made by the handler takes the place which it frees
    calls = 0;
    TERMINATE(0);
}
