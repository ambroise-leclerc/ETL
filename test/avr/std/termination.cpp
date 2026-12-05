/// @brief std::terminate reaches its handler, then the panic hook; quick_exit runs its handlers, then _Exit
#include "../../libstd_harness/harness.h"

#include <exception>
#include <stdlib.h>

#include <etlstd/platform.h>

static unsigned char step;

static void onQuickExit() {
    etl_harness::check(step == 2, __LINE__);
    step = 3;
}

static void onTerminate() {
    etl_harness::check(step == 0, __LINE__);
    step = 1;
}

// Replaces the default abort()
extern "C" [[noreturn]] void etlstd_panic(etlstd_panic_reason_t reason) noexcept {
    etl_harness::check(reason == ETLSTD_PANIC_TERMINATE, __LINE__);
    etl_harness::check(step == 1, __LINE__);
    step = 2;
    quick_exit(7);
}

// Replaces the weak definition of the runtime, to report and stop the simulator
extern "C" [[noreturn]] void _Exit(int status) noexcept {
    etl_harness::check(status == 7, __LINE__);
    etl_harness::check(step == 3, __LINE__);
    etl_harness::put(etl_harness::checks);
    etl_harness::put(" checks, ");
    etl_harness::put(etl_harness::failures);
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

int main() {
    etl_harness::check(at_quick_exit(onQuickExit) == 0, __LINE__);
    std::set_terminate(onTerminate);
    std::terminate();
}
