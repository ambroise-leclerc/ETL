// std::observable_checkpoint ([utility.undefined], P1494): it has no effect which a program can read back
#include "../libstd_harness/harness.h"

#include <utility>

#include <version>

#if __cplusplus > 202302L && __has_builtin(__builtin_observable_checkpoint)
static_assert(__cpp_lib_observable_checkpoint == 202506L);
static_assert(noexcept(std::observable_checkpoint()));
#elif defined(__cpp_lib_observable_checkpoint)
#error "the checkpoint macro is defined without the guarantee"
#endif

TEST_CASE("a checkpoint keeps the execution going") {
    int steps = 0;
    ++steps;
#if defined(__cpp_lib_observable_checkpoint)
    std::observable_checkpoint();
#endif
    ++steps;
    CHECK_EQ(steps, 2);
}
