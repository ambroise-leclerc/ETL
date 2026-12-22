/// @brief A static object which cannot register its destructor ends the program: the allocation hook gives no memory.
/// Built with the ETL_STD_NO_CXA_ATEXIT target property (static_unregistered.cpp), the object registers nothing and
/// the program reaches main.
#include "report.h"

#include <exception>

#include <etlstd/platform.h>

// Replaces the default hook: this program has no heap
extern "C" void *etlstd_allocate(size_t, size_t) noexcept { return nullptr; }

namespace {

#if defined(ETL_TEST_UNREGISTERED)
constexpr bool registers = false;
#else
constexpr bool registers = true;
#endif

void onTerminate() {
    etl_harness::check(registers, __LINE__); // before main
    report_and_stop();
}

// Its constructor runs before its registration, which fails
struct Registered {
    Registered() { std::set_terminate(onTerminate); }
    ~Registered() { etl_harness::check(false, __LINE__); }
} object;

} // namespace

int main() {
    etl_harness::check(!registers, __LINE__); // otherwise the object was not registered, and nothing said so
    report_and_stop();
}
