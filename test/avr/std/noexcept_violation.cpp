/// @brief An exception which would leave a noexcept function calls std::terminate, despite an outer handler
#include "report.h"

#include <exception>

static void onTerminate() {
    try {
        throw;
    } catch (int value) { etl_harness::check(value == 6, __LINE__); }
    report_and_stop();
}

[[gnu::noinline]] static void thrower() {
    volatile int input = 6;
    throw static_cast<int>(input);
}

[[gnu::noinline]] static void sealed() noexcept { thrower(); }

int main() {
    std::set_terminate(onTerminate);
    try {
        sealed();
    } catch (...) { etl_harness::check(false, __LINE__); }
    report_and_stop();
}
