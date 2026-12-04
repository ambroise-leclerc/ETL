// Freestanding part of <cstdlib> ([cstdlib.syn], [support.start.term])
#include "../libstd_harness/harness.h"

#include <cstdlib>

using handler = void();
extern "C" using c_handler = void();

template <typename F>
concept registers = requires(F *f) {
    std::atexit(f);
    std::at_quick_exit(f);
};
static_assert(registers<handler> && registers<c_handler>);
static_assert(noexcept(std::abort()) && noexcept(std::_Exit(0)) && noexcept(std::quick_exit(0)));
static_assert(__is_same(std::size_t, decltype(sizeof(0))));

static void nothing() {}
static_assert(noexcept(std::atexit(nothing)) && noexcept(std::at_quick_exit(nothing)));
static_assert(__is_same(decltype(std::atexit(nothing)), int) && __is_same(decltype(std::at_quick_exit(nothing)), int));
static_assert(__is_same(decltype(std::exit(0)), void));

TEST_CASE("termination handlers are registered", "[libstd][support]") {
    CHECK_EQ(std::atexit(nothing), 0);
    CHECK_EQ(std::at_quick_exit(nothing), 0);
}
