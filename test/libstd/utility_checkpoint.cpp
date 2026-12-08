// std::observable_checkpoint ([utility.undefined], P1494): it has no effect which a program can read back
#include "../libstd_harness/harness.h"

#include <utility>

#include <version>

#if __cplusplus > 202302L
#if __has_builtin(__builtin_observable_checkpoint)
static_assert(__cpp_lib_observable_checkpoint == 202506L);
#elif defined(__cpp_lib_observable_checkpoint)
#error "the checkpoint macro is defined without the guarantee"
#endif
static_assert(noexcept(std::observable_checkpoint()));
#endif

TEST_CASE("a checkpoint keeps the execution going") {
    int steps = 0;
    ++steps;
#if __cplusplus > 202302L
    std::observable_checkpoint();
#endif
    ++steps;
    CHECK_EQ(steps, 2);
}
