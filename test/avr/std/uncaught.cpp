/// @brief An exception without handler calls std::terminate, without unwinding, and is the current exception there
#include "report.h"

#include <exception>

static unsigned char destroyed;

struct Guard {
    ~Guard() { ++destroyed; }
};

static void onTerminate() {
    etl_harness::check(destroyed == 0, __LINE__);
    try {
        throw;
    } catch (int value) { etl_harness::check(value == 5, __LINE__); }
    report_and_stop();
}

int main() {
    std::set_terminate(onTerminate);
    const Guard guard;
    volatile int input = 5;
    throw static_cast<int>(input);
}
