// <debugging> ([debugging]). breakpoint() stops a program without debugger on the host: it is only compiled.
#include "../libstd_harness/harness.h"

#include <debugging>

#if __cplusplus > 202302L
static_assert(__cpp_lib_debugging == 202403L);
static_assert(noexcept(std::breakpoint()) && noexcept(std::breakpoint_if_debugging()) && noexcept(std::is_debugger_present()));

TEST_CASE("no debugger by default") {
    CHECK(!std::is_debugger_present());
    std::breakpoint_if_debugging();
    void (*stop)() noexcept = &std::breakpoint;
    CHECK(stop != nullptr);
}
#else
TEST_CASE("debugging needs C++26") { CHECK(true); }
#endif
