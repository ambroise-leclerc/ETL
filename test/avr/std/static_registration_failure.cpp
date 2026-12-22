/// @brief A static object which cannot register its destructor ends the program: the allocation hook gives no memory
#include "report.h"

#include <exception>

#include <etlstd/platform.h>

// Replaces the default hook: this program has no heap
extern "C" void *etlstd_allocate(size_t, size_t) noexcept { return nullptr; }

namespace {

void onTerminate() {
    etl_harness::check(true, __LINE__); // reached before main
    report_and_stop();
}

// Its constructor runs before its registration, which fails
struct Registered {
    Registered() { std::set_terminate(onTerminate); }
    ~Registered() { etl_harness::check(false, __LINE__); }
} object;

} // namespace

int main() {
    etl_harness::check(false, __LINE__); // the object was not registered, and nothing said so
    report_and_stop();
}
