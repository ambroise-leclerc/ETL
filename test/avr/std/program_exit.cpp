/// @brief _Exit, abort, quick_exit and exit on the target ([support.start.term]), with the handlers they must and
/// must not run
//
// _Exit and abort do not return and do not stop the simulator: the watchdog resets the processor, and the next boot
// checks what ran before. The state which survives is in .noinit.
#include "../../libstd_harness/harness.h"

#include <avr/wdt.h>
#include <stdlib.h>

namespace {

enum : uint8_t { after_quick_exit, after_underscore_exit, after_abort, in_exit };

struct Boot {
    unsigned magic;
    uint8_t step;
    uint8_t failures;
    uint8_t checks;
    uint8_t length; // of the trace
    char trace[8];
};
[[gnu::section(".noinit")]] Boot boot;
constexpr unsigned magic = 0xB007;

void check(bool ok, unsigned line) {
    ++boot.checks;
    if (!ok) {
        ++boot.failures;
        etl_harness::put("failed check, line ");
        etl_harness::put(static_cast<unsigned long>(line));
        etl_harness::endLine();
    }
}

void trace(char event) {
    if (boot.length < sizeof(boot.trace))
        boot.trace[boot.length++] = event;
}

bool traced(const char *expected) {
    uint8_t i = 0;
    for (; expected[i] != '\0'; ++i)
        if (i >= boot.length || boot.trace[i] != expected[i])
            return false;
    return i == boot.length;
}

[[noreturn]] void report() {
    etl_harness::put(static_cast<unsigned long>(boot.checks));
    etl_harness::put(" checks, ");
    etl_harness::put(static_cast<unsigned long>(boot.failures));
    etl_harness::put(" failed");
    etl_harness::endLine();
    etl_harness::put(boot.failures == 0 ? "PASS" : "FAIL");
    etl_harness::endLine();
    boot.magic = 0;
    cli();
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    sleep_enable();
    for (;;)
        sleep_cpu();
}

// A static object: destroyed by exit only, after the handlers which main registers
struct Static {
    ~Static() {
        trace('d');
        if (boot.step == in_exit) {
            check(traced("21d"), __LINE__);
            report();
        }
    }
} object;

void atexit_first() { trace('1'); }
void atexit_second() { trace('2'); }
void quick_first() { trace('a'); }
void quick_second() { trace('b'); }

void next(uint8_t step) {
    boot.step = step;
    boot.length = 0;
}

} // namespace

int main() {
    const bool watchdog = (MCUSR & (1 << WDRF)) != 0;
    MCUSR = 0;
    wdt_disable();

    if (boot.magic != magic) {
        boot = Boot{magic, after_quick_exit, 0, 0, 0, {}};
        check(atexit(atexit_first) == 0, __LINE__);
        check(at_quick_exit(quick_first) == 0, __LINE__);
        check(at_quick_exit(quick_second) == 0, __LINE__);
        wdt_enable(WDTO_120MS);
        quick_exit(0);
    }
    check(watchdog, __LINE__); // the previous step did not return and was ended by the watchdog

    switch (boot.step) {
    case after_quick_exit:
        // The at_quick_exit handlers in reverse order; no atexit handler, no static destructor
        check(traced("ba"), __LINE__);
        next(after_underscore_exit);
        check(atexit(atexit_first) == 0, __LINE__);
        check(at_quick_exit(quick_first) == 0, __LINE__);
        wdt_enable(WDTO_120MS);
        _Exit(0);
    case after_underscore_exit:
        check(traced(""), __LINE__);
        next(after_abort);
        check(atexit(atexit_first) == 0, __LINE__);
        check(at_quick_exit(quick_first) == 0, __LINE__);
        wdt_enable(WDTO_120MS);
        abort();
    case after_abort:
        check(traced(""), __LINE__);
        next(in_exit);
        check(atexit(atexit_first) == 0, __LINE__);
        check(atexit(atexit_second) == 0, __LINE__);
        check(at_quick_exit(quick_first) == 0, __LINE__);
        exit(0);
    default: check(false, __LINE__); report();
    }
}
