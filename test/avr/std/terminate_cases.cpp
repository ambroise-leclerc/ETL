/// @brief Situations in which the language or the library calls std::terminate ([except.terminate]): a throw
/// without exception to rethrow, an exception leaving a destructor during unwinding, rethrow_nested without nested
/// exception, and an exception leaving a function registered with atexit or at_quick_exit
//
// std::terminate does not return: its handler lets the watchdog reset the processor, and the next boot goes on with
// the next case. The state which survives is in .noinit.
#include "../../libstd_harness/harness.h"

#include <avr/wdt.h>
#include <exception>
#include <stdlib.h>

namespace {

enum : uint8_t {
    rethrow_without_exception,
    destructor_throws,
    null_nested_exception,
    exit_function_throws,
    quick_exit_function_throws,
    finished
};

struct Boot {
    unsigned magic;
    uint8_t step;
    uint8_t failures;
    uint8_t checks;
};
[[gnu::section(".noinit")]] Boot boot;
constexpr unsigned magic = 0x7E44;

void check(bool ok, unsigned line) {
    ++boot.checks;
    if (!ok) {
        ++boot.failures;
        etl_harness::put("failed check, line ");
        etl_harness::put(static_cast<unsigned long>(line));
        etl_harness::endLine();
    }
}

[[noreturn]] void nextBoot() {
    ++boot.step;
    wdt_enable(WDTO_120MS);
    for (;;) {}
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

uint8_t destroyed;

void onTerminate() {
    check(true, __LINE__); // the case called std::terminate
    if (boot.step == destructor_throws) {
        // The second exception is the one which ended the program
        try {
            throw;
        } catch (int value) { check(value == 2, __LINE__); } catch (...) {
            check(false, __LINE__);
        }
    }
    nextBoot();
}

struct ThrowingDestructor {
    ~ThrowingDestructor() noexcept(false) {
        ++destroyed;
        volatile int value = 2;
        throw static_cast<int>(value);
    }
};

[[gnu::noinline]] void throwBehindAThrowingDestructor() {
    const ThrowingDestructor object;
    volatile int value = 1;
    throw static_cast<int>(value);
}

void throwingExitFunction() {
    volatile int value = 3;
    throw static_cast<int>(value);
}

} // namespace

int main() {
    const bool watchdog = (MCUSR & (1 << WDRF)) != 0;
    MCUSR = 0;
    wdt_disable();

    if (boot.magic != magic)
        boot = Boot{magic, rethrow_without_exception, 0, 0};
    else
        check(watchdog, __LINE__); // the previous case did not return
    std::set_terminate(onTerminate);

    switch (boot.step) {
    case rethrow_without_exception:
        try {
            throw;
        } catch (...) { check(false, __LINE__); }
        break;
    case destructor_throws:
        try {
            throwBehindAThrowingDestructor();
        } catch (...) { check(false, __LINE__); }
        break;
    case null_nested_exception: {
        const std::nested_exception nothing; // constructed while no exception is handled
        check(!nothing.nested_ptr(), __LINE__);
        try {
            nothing.rethrow_nested();
        } catch (...) { check(false, __LINE__); }
        break;
    }
    case exit_function_throws:
        check(atexit(throwingExitFunction) == 0, __LINE__);
        try {
            exit(0);
        } catch (...) { check(false, __LINE__); }
        break;
    case quick_exit_function_throws:
        check(at_quick_exit(throwingExitFunction) == 0, __LINE__);
        try {
            quick_exit(0);
        } catch (...) { check(false, __LINE__); }
        break;
    default: report();
    }
    check(false, __LINE__); // the case returned
    nextBoot();
}
