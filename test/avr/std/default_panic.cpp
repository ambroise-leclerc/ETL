/// @brief std::terminate through the default panic hook ends in the abort of the runtime: no atexit function, no
/// static destructor
//
// This program must not name abort: only the platform library refers to it, after the linker has read the runtime.
#include "../../libstd_harness/harness.h"

#include <avr/wdt.h>
#include <exception>
#include <stdlib.h>

namespace {

constexpr unsigned magic = 0xB007;
[[gnu::section(".noinit")]] unsigned boot;
[[gnu::section(".noinit")]] bool ran;

struct Static {
    ~Static() { ran = true; }
} object;

void handler() { ran = true; }

} // namespace

int main() {
    const bool watchdog = (MCUSR & (1 << WDRF)) != 0;
    MCUSR = 0;
    wdt_disable();

    if (boot != magic) {
        boot = magic;
        ran = false;
        etl_harness::check(atexit(handler) == 0, __LINE__);
        wdt_enable(WDTO_120MS);
        std::terminate();
    }
    boot = 0;
    etl_harness::check(watchdog, __LINE__); // terminate did not return, and was ended by the watchdog
    etl_harness::check(!ran, __LINE__);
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
